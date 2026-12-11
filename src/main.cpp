#include <Arduino.h>
#include "dac_output.h"
#include "phase_capture.h"
#include "goertzel_capture.h"
#include "dpll_controller.h"
#include "com.h"
#include "eeprom_24lc16b.h"
#include "eeprom_config.h"
#include "dds_ad9833.h"
#include "dma_dithering_sqw.h"
#include "sonication_controller.h"
#include "adaptive_refinement.h"
#include "output_interlock.h"
#include <HardwareSerial.h>

namespace {
// Clamp PA5 before Arduino's constructors and peripheral setup.
void holdSonicationGateLowEarly()
{
  RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
  (void)RCC->AHB1ENR; // Allow the GPIO clock to reach the peripheral.
  GPIOA->BSRR = GPIO_BSRR_BR5;
  GPIOA->PUPDR = (GPIOA->PUPDR & ~(3U << 10)) | (2U << 10);
  GPIOA->OTYPER &= ~GPIO_OTYPER_OT5;
  GPIOA->MODER = (GPIOA->MODER & ~(3U << 10)) | (1U << 10);
}

using PreinitFunction = void (*)();
__attribute__((used, section(".preinit_array")))
PreinitFunction const holdGateBeforeArduino = holdSonicationGateLowEarly;
} // namespace

extern "C" void SystemClock_Config(void)
{
  // Keep the sonication gate inactive during clock setup and before setup().
  __HAL_RCC_GPIOA_CLK_ENABLE();
  GPIOA->BSRR = GPIO_BSRR_BR5;
  GPIO_InitTypeDef gatePin = {0};
  gatePin.Pin = GPIO_PIN_5;
  gatePin.Mode = GPIO_MODE_OUTPUT_PP;
  gatePin.Pull = GPIO_PULLDOWN;
  gatePin.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &gatePin);

  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
   */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
   * in the RCC_OscInitTypeDef structure.
   */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
   */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

#define HEARTBEAT_LED      PC13
#define HEARTBEAT_LED_PN      PC_13 // PinName form for digitalWriteFast()
#define LOCK_INDICATOR_LED_PN PC_10 // PinName form for digitalWriteFast()
#define LOCK_INDICATOR_LED PC10 // active high. Lock indicator when state changes to Locked.
void heartbeat();
void processSerialDebugCommand();
void processDPLL();
void processBodeSweep();
bool isBodeSweepActive();
void stopBodeSweep();
void debugPrint();
void sendMonitorStream();
void commandProccessor();
void setupSerialDebug();
// All loop-config state lives in dpll_controller (accessible via dpll:: getters/setters).
// Default values are set there; use opcode or UART command to change at runtime.
HardwareSerial DebugPort(PA10, PA9); // RX, TX

static PhaseSource s_phaseSource = kDefaultPhaseSource;
void setPhaseSource(PhaseSource source);

static void stopAllSonication()
{
  sonication::stop();
  stopBodeSweep(); // Also cancel pulses that have not started yet.
}

static void shutdownOutputs()
{
  output_interlock::latchShutdown();
  sonication::stop();
  dpll::invalidateTrackingMemory();
  dpll::shutdown();
  stopBodeSweep();
}

static void resumeClosedLoop()
{
  output_interlock::resume();
  dpll::setManualMode(false);
  dpll::enable(true);
}

static bool loadEepromConfigAtRuntime()
{
  PhaseSource source = s_phaseSource;
  if (!eeprom_config::loadSavedConfig(source)) return false;
  setPhaseSource(source);
  return true;
}

static bool resetEepromConfig()
{
  const bool ok = eeprom_config::resetConfig();
  // Like the other runtime settings, reset the phase source even if erase fails.
  setPhaseSource(kDefaultPhaseSource);
  return ok;
}

void setup()
{
  // Hold the sonication gate LOW before serial, LED self-test, or generator setup.
  sonication::begin();
  setupSerialDebug();
  com::begin();
  pinMode(HEARTBEAT_LED, OUTPUT);
  digitalWriteFast(HEARTBEAT_LED_PN, HIGH);
  pinMode(LOCK_INDICATOR_LED, OUTPUT);
  digitalWriteFast(LOCK_INDICATOR_LED_PN, LOW);
  // Startup self-test: blink lock indicator LED 3 times (active HIGH)
  for (int i = 0; i < 3; i++) {
    digitalWriteFast(LOCK_INDICATOR_LED_PN, HIGH);
    delay(80);
    digitalWriteFast(LOCK_INDICATOR_LED_PN, LOW);
    delay(80);
  }

  // 1. Initialize 24LC16B I2C EEPROM on PB6 (SCL) and PB7 (SDA)
  if (eeprom::begin(PB6, PB7, 400000))
  {
    DebugPort.println(F("EEPROM 24LC16B: Initialized and detected on I2C (PB6/PB7)"));
  }
  else
  {
    DebugPort.println(F("EEPROM 24LC16B: WARNING - Device not responding on I2C (check wiring/pullups)"));
  }

  // 2. Load configuration from EEPROM first, or establish default parameters
  // Restore the selection before starting either capture backend.
  if (eeprom_config::loadSavedConfig(s_phaseSource))
  {
    DebugPort.println(F("EEPROM: Saved DPLL configuration loaded and applied."));
  }
  else
  {
    // Apply baseline default DPLL & Frequency parameters (PWM Dither default)
    dpll::setGeneratorSource(dpll::GENERATOR_SOURCE_PWM_DITHER);
    dpll::begin(1.65f, 0.01f, 0.1f, 0.0f);
    dpll::setTargetPhase(600.0f);
    dpll::setOutputLimits(0.0f, 3.3f);
    dpll::setMaxSlew(20000.0f);
    dpll::setDdsCenterFreq(28000.0f);
    dpll::setDdsFreqLimits(20000.0f, 40000.0f);
    DebugPort.println(F("EEPROM: Using default DPLL configuration (PWM Dither)."));
  }

  // 3. Initialize hardware peripherals according to the active configuration:

  // DAC control output: PA4, configured with active center voltage (or 1.65 V neutral in frequency mode)
  dac::begin();
  if (dpll::isFrequencyGenerator())
  {
    dac::setVoltage(1.65f); // park DAC at neutral mid-scale
  }
  else
  {
    dac::setVoltage(dpll::getCenterVoltage());
  }

  // Initialize frequency generator:
  // AD9833 DDS is retired and PA5 is reassigned to Sonication Pulse Controller.
  // Fallback any DDS selection directly to STM32 TIM1 PWM Dithering (PA8).
  if (dpll::getGeneratorSource() == dpll::GENERATOR_SOURCE_DDS)
  {
    dpll::setGeneratorSource(dpll::GENERATOR_SOURCE_PWM_DITHER);
  }

  if (dpll::getGeneratorSource() == dpll::GENERATOR_SOURCE_PWM_DITHER)
  {
    dma_sqw::begin(dpll::getDdsCenterFreq());
    DebugPort.printf("PWM Dither Generator: Initialized on PA8 (TIM1_CH1, Res: %.4f Hz, Freq: %.2f Hz)\n",
                     dma_sqw::getResolution(dpll::getDdsCenterFreq()), dma_sqw::getFrequency());
  }

  // Pulse Sonication Controller on PA5 was initialized before all other peripherals.
  DebugPort.println(F("Sonication Controller: Initialized on PA5 (TIM4 1ms HW Timer)"));

  // Initialize Goertzel Dual Simultaneous ADC Front-End on PC4 (Current) & PA7 (Drive Ref) @ 750 kSPS
  if (s_phaseSource == PHASE_SOURCE_GOERTZEL) {
    goertzel_capture::begin();
    DebugPort.println(F("Goertzel Dual ADC Front-End: Initialized on PC4 & PA7 (750 kSPS, TIM3 TRGO)"));
  }

  // Initialize 32-bit Input Capture on TIM2:
  // PA0 = Reference input (Rising/Falling edge trigger from configuration)
  // PA1 = ZCD feedback input (Rising/Falling edge trigger from configuration)
  // zcdTimeoutMs is set to 30 ms to avoid false signal-loss dropouts during sonication.
  phase_capture::begin(PA0, PA1, phase_capture::getRefEdge(), phase_capture::getZcdEdge(), 30);
  phase_capture::setEnabled(s_phaseSource == PHASE_SOURCE_ZCD);
  sonication::enforceIdleLow();
}

void loop()
{
  sonication::enforceIdleLow();
  // Continuously poll Goertzel ADC blocks at active generator drive frequency
  const float currentDriveFreq = dpll::isFrequencyGenerator() ? dma_sqw::getFrequency() : dpll::getDdsCenterFreq();
  if (s_phaseSource == PHASE_SOURCE_GOERTZEL) goertzel_capture::poll(currentDriveFreq);

  processBodeSweep();
  processDPLL();
  com::receive_command();
  commandProccessor();
  processSerialDebugCommand();
  sendMonitorStream();
  // Sonication status reporting only (UI progress). No interaction with the DPLL / generator.
  {
    static uint32_t s_lastSonicStatusMs = 0;
    const uint32_t nowSonicMs = millis();
    const bool changed = sonication::hasStateChanged();
    if (changed || (nowSonicMs - s_lastSonicStatusMs >= 100U)) {
      sonication::Status st = sonication::getStatus();
      if (changed || st.state != sonication::STATE_IDLE) {
        sonication::clearStateChanged();
        s_lastSonicStatusMs = nowSonicMs;
        com::sendPacket(OPCODE_GET_SONICATION_STATUS, 0, (const uint8_t *)&st, sizeof(st));
      }
    }
  }
  com::FlushTxQueue(); // flush any pending packets to USB
  //debugPrint();
  heartbeat();
}

void setupSerialDebug()
{
  DebugPort.begin(115200);
  DebugPort.println(F("DPLL Ultrasonic Frequency Tracking"));
  DebugPort.println(F("Type 'help' for commands."));
}
void commandProccessor()
{
  static ComPacket RxPacket;
  // Drain the entire RX queue per loop cycle so a burst of opcodes (e.g. the
  // host's stream-enable + 13-opcode GET refresh) is fully processed in one
  // pass without blocking the control loop for long.
  if (com::getAvailableRxPackets(&RxPacket) != ILEGAL_OPCODE)
  {
    const uint16_t opcode = RxPacket.header.opcode;
    const uint8_t *pl = RxPacket.payload;
    const uint16_t plen = RxPacket.header.payloadLength - 1U; // data bytes, excludes checksum

    // Debug: print every incoming opcode so we can see what the host sends.
    // Useful when debugging "no data" issues over the debug port (serial monitor).
#ifdef DEBUG_COM_RX
    DebugPort.printf("[RX] opcode=0x%04X len=%u\n", opcode, plen);
#endif

    // Payload helpers (little-endian, host sends the same layout).
    auto payloadFloat = [&]() -> float {
      float f;
      memcpy(&f, pl, sizeof(f));
      return f;
    };
    auto payloadU32 = [&]() -> uint32_t {
      return (uint32_t)pl[0] | ((uint32_t)pl[1] << 8) |
             ((uint32_t)pl[2] << 16) | ((uint32_t)pl[3] << 24);
    };
    auto sendFloat = [&](uint16_t resp, float v) {
      com::sendPacket(resp, 0, (const uint8_t *)&v, sizeof(v));
    };
    auto sendU32 = [&](uint16_t resp, uint32_t v) {
      com::sendPacket(resp, 0, (const uint8_t *)&v, sizeof(v));
    };
    auto sendBool = [&](uint16_t resp, bool v) {
      uint8_t b = v ? 1 : 0;
      com::sendPacket(resp, 0, &b, 1);
    };

    switch (opcode)
    {
      case OPCODE_GET_VERSION:
      {
        // Null-terminated version string — the DAQ parser reads until '\0'.
        const char *version = "DPLL v2.0.6";
        com::sendPacket(OPCODE_GET_VERSION, 0, (const uint8_t *)version, strlen(version) + 1);
        break;
      }
      case OPCODE_SET_ALLOW_SEND_STREAM:
        if (plen >= 1)
        {
          com::SetAllowSendStream(pl[0] != 0);
          sendBool(OPCODE_GET_ALLOW_SEND_STREAM, com::GetAllowSendStream());
        }
        break;
      case OPCODE_GET_ALLOW_SEND_STREAM:
        sendBool(OPCODE_GET_ALLOW_SEND_STREAM, com::GetAllowSendStream());
        break;

      // --- PID gains (float LE) ---
      case OPCODE_SET_KP:
        if (plen >= 4) dpll::setGains(payloadFloat(), dpll::getKi());
        break;
      case OPCODE_GET_KP:
        sendFloat(OPCODE_GET_KP, dpll::getKp());
        break;
      case OPCODE_SET_KI:
        if (plen >= 4) dpll::setGains(dpll::getKp(), payloadFloat());
        break;
      case OPCODE_GET_KI:
        sendFloat(OPCODE_GET_KI, dpll::getKi());
        break;
      case OPCODE_SET_KD:
        if (plen >= 4) dpll::setKd(payloadFloat());
        break;
      case OPCODE_GET_KD:
        sendFloat(OPCODE_GET_KD, dpll::getKd());
        break;

      // --- Center / target / slew (float LE) ---
      case OPCODE_SET_CENTER_VOLTAGE:
        if (plen >= 4)
        {
          float v = payloadFloat();
          if (v >= 0.0f && v <= 3.3f)
            dpll::setCenterVoltage(v);
        }
        break;
      case OPCODE_GET_CENTER_VOLTAGE:
        sendFloat(OPCODE_GET_CENTER_VOLTAGE, dpll::getCenterVoltage());
        break;
      case OPCODE_SET_TARGET_PHASE:
        if (plen >= 4) dpll::setTargetPhase(payloadFloat());
        break;
      case OPCODE_GET_TARGET_PHASE:
        sendFloat(OPCODE_GET_TARGET_PHASE, dpll::getTargetPhase());
        break;
      case OPCODE_SET_MAX_SLEW:
        if (plen >= 4)
        {
          float v = payloadFloat();
          if (v > 0.0f) dpll::setMaxSlew(v);
        }
        break;
      case OPCODE_GET_MAX_SLEW:
        sendFloat(OPCODE_GET_MAX_SLEW, dpll::getMaxSlew());
        break;

      // --- Output limits (two floats LE) ---
      case OPCODE_SET_OUTPUT_LIMITS:
        if (plen >= 8)
        {
          float minV = payloadFloat();
          float maxV;
          memcpy(&maxV, pl + 4, sizeof(maxV));
          dpll::setOutputLimits(minV, maxV);
        }
        break;
      case OPCODE_GET_OUTPUT_LIMITS:
      {
        // Firmware only exposes a fixed 0..3.3 V clamp via the controller.
        float limits[2] = {0.0f, 3.3f};
        com::sendPacket(OPCODE_GET_OUTPUT_LIMITS, 0, (const uint8_t *)limits, sizeof(limits));
        break;
      }

      // --- Loop enable / reset / shutdown / voltage ---
      case OPCODE_SET_ENABLE_LOOP:
        if (plen >= 1)
        {
          bool on = pl[0] != 0;
          if (on) resumeClosedLoop();
          else dpll::setManualMode(true);
        }
        break;
      case OPCODE_GET_LOOP_ENABLE:
        sendBool(OPCODE_GET_LOOP_ENABLE, dpll::isEnabled() && !dpll::getManualMode());
        break;
      case OPCODE_RESET_LOOP:
        dpll::setManualMode(false);
        dpll::reset();
        dpll::enable(true);
        break;
      case OPCODE_SHUTDOWN_LOOP:
        shutdownOutputs();
        break;
      case OPCODE_SET_VOLTAGE:
        DebugPort.println(F("[DPLL] DAC voltage command rejected: PA8 PWM is the only generator."));
        break;
      case OPCODE_GET_VOLTAGE:
        sendFloat(OPCODE_GET_VOLTAGE, dpll::lastVoltage());
        break;

      // --- Loop / acquisition config ---
      case OPCODE_SET_LOOP_PERIOD:
        if (plen >= 4)
        {
          uint32_t v = payloadU32();
          if (v >= 1 && v <= 1000) dpll::setLoopPeriodMs(v);
        }
        break;
      case OPCODE_GET_LOOP_PERIOD:
        sendU32(OPCODE_GET_LOOP_PERIOD, dpll::getLoopPeriodMs());
        break;
      case OPCODE_SET_LOCK_THRESHOLD:
        if (plen >= 4) dpll::setLockThresholdNs(payloadFloat());
        break;
      case OPCODE_GET_LOCK_THRESHOLD:
        sendFloat(OPCODE_GET_LOCK_THRESHOLD, dpll::getLockThresholdNs());
        break;
      case OPCODE_SET_MANUAL_MODE:
        if (plen >= 1)
        {
          bool on = pl[0] != 0;
          dpll::setManualMode(on);
          if (on) {
            dpll::enable(false);
            DebugPort.println("[DPLL] Manual test mode engaged (closed loop disabled)");
          } else if (output_interlock::isShutdown()) {
            DebugPort.println(F("[DPLL] Shutdown active; explicit Run/Enable required."));
          } else {
            dpll::enable(true);
            DebugPort.println("[DPLL] Closed loop tracking resumed");
          }
        }
        break;
      case OPCODE_GET_MANUAL_MODE:
        sendBool(OPCODE_GET_MANUAL_MODE, dpll::getManualMode());
        break;
      case OPCODE_SET_LOCK_HOLD_CYCLES:
        if (plen >= 4) dpll::setLockHoldCycles(payloadU32());
        break;
      case OPCODE_GET_LOCK_HOLD_CYCLES:
        sendU32(OPCODE_GET_LOCK_HOLD_CYCLES, dpll::getLockHoldCycles());
        break;
      case OPCODE_SET_LOCK_MEMORY_TIMEOUT:
        if (plen >= 4) dpll::setLockMemoryTimeoutMs(payloadU32());
        break;
      case OPCODE_GET_LOCK_MEMORY_TIMEOUT:
        sendU32(OPCODE_GET_LOCK_MEMORY_TIMEOUT, dpll::getLockMemoryTimeoutMs());
        break;
      case OPCODE_SET_SIGNAL_LOSS_BEHAVIOR:
        if (plen >= 1)
        {
          uint8_t b = pl[0];
          if (b <= 2) dpll::setSignalLossBehavior((dpll::SignalLossBehavior)b);
        }
        break;
      case OPCODE_GET_SIGNAL_LOSS_BEHAVIOR:
      {
        uint8_t b = (uint8_t)dpll::getSignalLossBehavior();
        com::sendPacket(OPCODE_GET_SIGNAL_LOSS_BEHAVIOR, 0, &b, 1);
        break;
      }
      case OPCODE_SET_STREAM_PERIOD:
        if (plen >= 4)
        {
          uint32_t v = payloadU32();
          if (v >= 1 && v <= 65535) dpll::setStreamPeriodMs(v);
        }
        break;
      case OPCODE_GET_STREAM_PERIOD:
        sendU32(OPCODE_GET_STREAM_PERIOD, dpll::getStreamPeriodMs());
        break;
      case OPCODE_GET_EEPROM_STATUS:
      {
        uint8_t st = eeprom::isConnected() ? 1 : 0;
        com::sendPacket(OPCODE_GET_EEPROM_STATUS, 0, &st, 1);
        break;
      }
      case OPCODE_SAVE_CONFIG_EEPROM:
      {
        bool ok = eeprom_config::saveCurrentConfig(s_phaseSource);
        uint8_t st = ok ? 1 : 0;
        com::sendPacket(OPCODE_SAVE_CONFIG_EEPROM, 0, &st, 1);
        DebugPort.printf("[EEPROM] Save configuration: %s\n", ok ? "OK" : "FAILED");
        break;
      }
      case OPCODE_LOAD_CONFIG_EEPROM:
      {
        bool ok = loadEepromConfigAtRuntime();
        uint8_t st = ok ? 1 : 0;
        com::sendPacket(OPCODE_LOAD_CONFIG_EEPROM, 0, &st, 1);
        DebugPort.printf("[EEPROM] Load configuration: %s\n", ok ? "OK" : "FAILED");
        break;
      }
      case OPCODE_RESET_CONFIG_EEPROM:
      {
        bool ok = resetEepromConfig();
        uint8_t st = ok ? 1 : 0;
        com::sendPacket(OPCODE_RESET_CONFIG_EEPROM, 0, &st, 1);
        DebugPort.printf("[EEPROM] Reset configuration: %s\n", ok ? "OK" : "FAILED");
        break;
      }
      case OPCODE_SET_GENERATOR_SOURCE:
        if (plen >= 1)
        {
          uint8_t src = pl[0];
          if (src == 1 || src == 2)
          {
            if (src == 1)
            {
              DebugPort.println(F("[DPLL] Source DDS (1) requested -> Auto-fallback to PWM Dither (2) (PA5 used for Sonication)"));
            }
            dpll::setGeneratorSource((dpll::GeneratorSource)src);
            uint8_t actualSrc = (uint8_t)dpll::getGeneratorSource();
            DebugPort.printf("[DPLL] Generator source set to: PWM Dither (TIM1 PA8), id=%u\n", actualSrc);
          }
          else DebugPort.println(F("[DPLL] DAC source rejected: PA8 PWM is the only generator."));
        }
        break;
      case OPCODE_GET_GENERATOR_SOURCE:
      {
        uint8_t src = (uint8_t)dpll::getGeneratorSource();
        com::sendPacket(OPCODE_GET_GENERATOR_SOURCE, 0, &src, 1);
        break;
      }
      case OPCODE_SET_DDS_FREQ_BOUNDS:
        if (plen >= 8)
        {
          float minHz, maxHz;
          memcpy(&minHz, pl, 4);
          memcpy(&maxHz, pl + 4, 4);
          dpll::setDdsFreqLimits(minHz, maxHz);
          DebugPort.printf("[DPLL] DDS bounds set: %.1f - %.1f Hz\n", minHz, maxHz);
        }
        break;
      case OPCODE_GET_DDS_FREQ_BOUNDS:
      {
        float bounds[2] = { dpll::getDdsMinFreq(), dpll::getDdsMaxFreq() };
        com::sendPacket(OPCODE_GET_DDS_FREQ_BOUNDS, 0, (const uint8_t *)bounds, sizeof(bounds));
        break;
      }
      case OPCODE_SET_DDS_CENTER_FREQ:
        if (plen >= 4)
        {
          dpll::setDdsCenterFreq(payloadFloat());
          DebugPort.printf("[DPLL] DDS center freq set: %.1f Hz\n", dpll::getDdsCenterFreq());
        }
        break;
      case OPCODE_GET_DDS_CENTER_FREQ:
        sendFloat(OPCODE_GET_DDS_CENTER_FREQ, dpll::getDdsCenterFreq());
        break;
      case OPCODE_SET_DDS_MANUAL_FREQ:
        if (plen >= 4)
        {
          float f = payloadFloat();
          if (dma_sqw::isSupportedFrequency(f))
          {
            dpll::setManualMode(true);
            dpll::manualSetFreq(f);
            DebugPort.printf("[DPLL] Manual DDS frequency set: %.2f Hz\n", f);
          }
        }
        break;
      case OPCODE_GET_DDS_MANUAL_FREQ:
        sendFloat(OPCODE_GET_DDS_MANUAL_FREQ, dpll::lastFrequency());
        break;
      case OPCODE_SET_DDS_MCO_CLOCK:
        if (plen >= 1)
        {
          uint8_t clkSel = pl[0];
          if (dds::setMcoClock((dds::McoClockSelection)clkSel))
          {
            DebugPort.printf("[DDS] MCO Clock set to: %s (%u Hz, Res: %.6f Hz)\n",
                             dds::getMcoClockName(), dds::getMclkFreq(), dds::getResolution());
          }
        }
        break;
      case OPCODE_GET_DDS_MCO_CLOCK:
      {
        uint8_t clkSel = (uint8_t)dds::getMcoClock();
        com::sendPacket(OPCODE_GET_DDS_MCO_CLOCK, 0, &clkSel, 1);
        break;
      }
      case OPCODE_SET_CAPTURE_EDGE:
        if (plen >= 2)
        {
          uint8_t refE = pl[0];
          uint8_t zcdE = pl[1];
          if (refE <= 1 && zcdE <= 1) {
            if (refE != phase_capture::getRefEdge() || zcdE != phase_capture::getZcdEdge()) {
              dpll::invalidateTrackingMemory();
            }
            phase_capture::setRefEdge((phase_capture::EdgePolarity)refE);
            phase_capture::setZcdEdge((phase_capture::EdgePolarity)zcdE);
            DebugPort.printf("[CAPTURE] Edge polarity set: REF=%s, ZCD=%s\n",
                             refE == 1 ? "FALLING" : "RISING",
                             zcdE == 1 ? "FALLING" : "RISING");
          } else DebugPort.println(F("[CAPTURE] Both-edge mode rejected: select rising or falling."));
        }
        break;
      case OPCODE_GET_CAPTURE_EDGE:
      {
        uint8_t edges[2] = {
          (uint8_t)phase_capture::getRefEdge(),
          (uint8_t)phase_capture::getZcdEdge()
        };
        com::sendPacket(OPCODE_GET_CAPTURE_EDGE, 0, edges, sizeof(edges));
        break;
      }
      case OPCODE_SET_TRACKING_DIR:
        if (plen >= 1)
        {
          uint8_t dir = pl[0];
          if (dir <= 1)
          {
            dpll::setTrackingDirection((dpll::TrackingDirection)dir);
            DebugPort.printf("[DPLL] Tracking direction set to: %s\n",
                             dir == 1 ? "INVERTED (Parallel fp)" : "NORMAL (Series fs)");
          }
        }
        break;
      case OPCODE_GET_TRACKING_DIR:
      {
        uint8_t dir = (uint8_t)dpll::getTrackingDirection();
        com::sendPacket(OPCODE_GET_TRACKING_DIR, 0, &dir, 1);
        break;
      }
      case OPCODE_START_SONICATION:
        if (plen >= 12)
        {
          uint32_t onTimeMs = 0, restTimeMs = 0, cycles = 0;
          memcpy(&onTimeMs, pl, 4);
          memcpy(&restTimeMs, pl + 4, 4);
          memcpy(&cycles, pl + 8, 4);

          // Sonication gate (PA5) is fully independent of the generator / DPLL tracking.
          const bool started = sonication::start(onTimeMs, restTimeMs, cycles);
          sonication::Status st = sonication::getStatus();
          com::sendPacket(OPCODE_GET_SONICATION_STATUS, 0, (const uint8_t *)&st, sizeof(st));
          if (started) DebugPort.printf("[SONICATION] Started: On=%u ms, Rest=%u ms, Cycles=%u\n", onTimeMs, restTimeMs, cycles);
          else DebugPort.println(F("[SONICATION] Start rejected: shutdown active or invalid request."));
        }
        break;
      case OPCODE_STOP_SONICATION:
      {
        stopAllSonication();
        sonication::Status st = sonication::getStatus();
        com::sendPacket(OPCODE_GET_SONICATION_STATUS, 0, (const uint8_t *)&st, sizeof(st));
        DebugPort.println(F("[SONICATION] Stopped / Aborted"));
        break;
      }
      case OPCODE_GET_SONICATION_STATUS:
      {
        sonication::Status st = sonication::getStatus();
        com::sendPacket(OPCODE_GET_SONICATION_STATUS, 0, (const uint8_t *)&st, sizeof(st));
        break;
      }
      case OPCODE_START_BODE_SWEEP:
        if (plen >= 20)
        {
          float startF = 0.0f, stopF = 0.0f, stepF = 0.0f;
          uint32_t pulseOnMs = 0, restGapMs = 0;
          memcpy(&startF, pl, 4);
          memcpy(&stopF, pl + 4, 4);
          memcpy(&stepF, pl + 8, 4);
          memcpy(&pulseOnMs, pl + 12, 4);
          memcpy(&restGapMs, pl + 16, 4);
          extern void startBodeSweep(float startFreq, float stopFreq, float stepFreq, uint32_t pulseOnMs, uint32_t restGapMs);
          extern void startAdaptiveSweep(float low, float high, float resolution, uint32_t pulse, uint32_t gap, uint8_t mode, uint16_t budget, uint8_t stagePoints);
          if (plen == 24) {
            uint16_t budget; memcpy(&budget, pl + 21, 2);
            startAdaptiveSweep(startF, stopF, stepF, pulseOnMs, restGapMs, pl[20], budget, pl[23]);
          }
          else if (plen == 20) startBodeSweep(startF, stopF, stepF, pulseOnMs, restGapMs);
        }
        break;
      case OPCODE_STOP_BODE_SWEEP:
      {
        stopBodeSweep();
        break;
      }
      case OPCODE_SET_PHASE_SOURCE:
        if (plen >= 1)
        {
          uint8_t src = pl[0];
          setPhaseSource((src == 0) ? PHASE_SOURCE_ZCD : PHASE_SOURCE_GOERTZEL);
          DebugPort.printf("[DPLL] Phase Measurement Source set to: %s\n",
                           s_phaseSource == PHASE_SOURCE_GOERTZEL ? "Goertzel Dual ADC (PC4/PA7)" : "ZCD Input Capture (PA0/PA1)");
        }
        break;
      case OPCODE_GET_PHASE_SOURCE:
      {
        uint8_t src = (uint8_t)s_phaseSource;
        com::sendPacket(OPCODE_GET_PHASE_SOURCE, 0, &src, 1);
        break;
      }
      case OPCODE_TRIGGER_ADC_SNAPSHOT:
      {
        uint16_t curBuf[240];
        uint16_t refBuf[240];
        uint16_t actualCount = 0;
        float driveFreqHz = 0.0f;
        float frontEndAtten = 0.3333f;
        if (goertzel_capture::captureSnapshot(curBuf, refBuf, 240, actualCount, driveFreqHz, frontEndAtten))
        {
          uint8_t payload[COM_PAYLOAD_MAX_SIZE];
          AdcSnapshotHeader hdr{};
          hdr.channel = 0; // 0 = PC4 Current Sense
          hdr.reserved = 0;
          hdr.sampleCount = actualCount;
          hdr.sampleRateHz = 750000;
          hdr.driveFreqHz = driveFreqHz;
          hdr.vRefVolts = 1.65f;
          hdr.frontEndAtten = frontEndAtten;

          // Send Channel 0 (PC4 Current)
          memcpy(payload, &hdr, sizeof(AdcSnapshotHeader));
          memcpy(payload + sizeof(AdcSnapshotHeader), curBuf, actualCount * sizeof(uint16_t));
          com::sendPacket(OPCODE_ADC_SNAPSHOT_DATA, 0, payload, sizeof(AdcSnapshotHeader) + actualCount * sizeof(uint16_t));

          // Send Channel 1 (PA7 Drive Reference)
          hdr.channel = 1;
          memcpy(payload, &hdr, sizeof(AdcSnapshotHeader));
          memcpy(payload + sizeof(AdcSnapshotHeader), refBuf, actualCount * sizeof(uint16_t));
          com::sendPacket(OPCODE_ADC_SNAPSHOT_DATA, 1, payload, sizeof(AdcSnapshotHeader) + actualCount * sizeof(uint16_t));

          com::FlushTxQueue();
        }
        break;
      }
      case OPCODE_SET_GOERTZEL_BURDEN:
        if (plen >= 20)
        {
          float rB = 50.0f, cB = 6.8e-9f, lS = 24.0e-3f, ctN = 100.0f, atten = 0.333333f;
          goertzel_capture::BurdenModel curBm = goertzel_capture::getBurdenModel();
          float pOff = curBm.phaseOffsetDeg;
          bool compEn = curBm.burdenCompEnabled;
          memcpy(&rB,    pl + 0,  4);
          memcpy(&cB,    pl + 4,  4);
          memcpy(&lS,    pl + 8,  4);
          memcpy(&ctN,   pl + 12, 4);
          memcpy(&atten, pl + 16, 4);
          if (plen >= 24) memcpy(&pOff, pl + 20, 4);
          if (plen >= 25) compEn = (pl[24] != 0);
          goertzel_capture::setBurdenModel(rB, cB, lS, ctN, atten, pOff, compEn);
          if (plen >= 34) {
            float refR, refC;
            memcpy(&refR, pl + 25, 4);
            memcpy(&refC, pl + 29, 4);
            goertzel_capture::setReferenceModel(refR, refC, pl[33] != 0);
          }
          goertzel_capture::BurdenModel bm = goertzel_capture::getBurdenModel();
          DebugPort.printf("[GOERTZEL] Burden updated: R=%.2f Ohm, C=%.3f nF, L=%.3f mH, CT=1:%.1f, Atten=%.4f, Offset=%.1f deg, Comp=%s\n",
                           bm.rBurdenOhms, bm.cBurdenFarads * 1e9f, bm.lSecHenries * 1e3f,
                           bm.ctTurnsRatio, bm.frontEndAtten, bm.phaseOffsetDeg,
                           bm.burdenCompEnabled ? "ON" : "OFF");
        }
        break;
      case OPCODE_GET_GOERTZEL_BURDEN:
      {
        goertzel_capture::BurdenModel bm = goertzel_capture::getBurdenModel();
        uint8_t buf[34];
        float vals[6] = { bm.rBurdenOhms, bm.cBurdenFarads, bm.lSecHenries, bm.ctTurnsRatio, bm.frontEndAtten, bm.phaseOffsetDeg };
        memcpy(buf, vals, 24);
        buf[24] = bm.burdenCompEnabled ? 1 : 0;
        memcpy(buf + 25, &bm.refResistanceOhms, 4);
        memcpy(buf + 29, &bm.refCapacitanceFarads, 4);
        buf[33] = bm.refCompEnabled ? 1 : 0;
        com::sendPacket(OPCODE_GET_GOERTZEL_BURDEN, 0, buf, sizeof(buf));
        break;
      }
    }
  }
}
void debugPrint()
{
  // --- Status print (500 ms) ---
  static uint32_t lastPrint = 0;
  if (millis() - lastPrint >= 500)
  {
    lastPrint = millis();

    phase_capture::CaptureData data = phase_capture::getData();
    const char *manual = dpll::getManualMode() ? " [MANUAL]" : "";
    if (data.valid)
    {
      float absPhase = fabsf(data.phaseDiffNs - dpll::getTargetPhase());
      const char *state = (absPhase <= dpll::getLockThresholdNs()) ? "LOCK" : "TRACK";
      DebugPort.printf("%s%s | Freq: %.2f Hz | Phase: %.1f ns | Period: %.2f us | DAC: %.2f V\n",
                    state, manual,
                    data.frequencyHz,
                    data.phaseDiffNs,
                    phase_capture::ticksToUs(data.periodTicks),
                    dac::lastRaw() * (3.3f / 4095.0f));
    }
    else if (data.refValid && !data.zcdPresent)
    {
      DebugPort.printf("WAIT ZCD%s | REF Freq: %.2f Hz | Power Enable OFF / ZCD missing | DAC: %.2f V\n",
                    manual,
                    data.frequencyHz,
                    dac::lastRaw() * (3.3f / 4095.0f));
    }
    else
    {
      DebugPort.printf("NO REF SIGNAL%s | Waiting for generator input on PA0... | DAC: %.2f V\n",
                    manual,
                    dac::lastRaw() * (3.3f / 4095.0f));
    }
  }
}
// State machine states for DPLL controller
enum DpllState : uint8_t {
  STATE_NO_SIGNAL = 0,
  STATE_ACQUIRING,
  STATE_TRACKING,
  STATE_LOCKED
};
static DpllState s_dpllState = STATE_NO_SIGNAL;
static phase_capture::CaptureData s_latestCaptureData{};
static float s_latestFilteredPhaseNs = 0.0f;
static bool  s_haveFilteredPhase     = false;
static float s_holdPhaseNs           = 0.0f;

void setPhaseSource(PhaseSource source)
{
  if (source == s_phaseSource) return;
  dpll::invalidateTrackingMemory();
  if (source == PHASE_SOURCE_ZCD) goertzel_capture::stop();
  else goertzel_capture::begin();
  s_phaseSource = source;
  phase_capture::setEnabled(source == PHASE_SOURCE_ZCD);
  phase_capture::resetFilterState();
  s_latestCaptureData = {};
  s_haveFilteredPhase = false;
  s_dpllState = STATE_NO_SIGNAL;
}

// Fixed-rate monitor stream — runs independently of the settling window.
// Rate is set by dpll::getStreamPeriodMs() (default 100 ms = 10 Hz).
// Sends a packet for ALL states: LOCK, TRACK, WAIT_ZCD, NO_REF.
void sendMonitorStream()
{
  if (!com::GetAllowSendStream()) return;

  static uint32_t lastStream = 0;
  uint32_t nowMs = millis();
  if (nowMs - lastStream < dpll::getStreamPeriodMs()) return;
  lastStream = nowMs;

  phase_capture::CaptureData data = s_latestCaptureData;
  if (data.periodTicks == 0U) {
    data = phase_capture::getData();
  }
  float currentDacV = dac::lastRaw() * (3.3f / 4095.0f);

  const goertzel_capture::GoertzelMetrics gTel = goertzel_capture::getMetrics();
  const bool useGoertzel = (s_phaseSource == PHASE_SOURCE_GOERTZEL);

  const bool isSignalActive = (s_dpllState != STATE_NO_SIGNAL) || dpll::getManualMode();
  const bool isPhaseValid   = isSignalActive && (useGoertzel ? gTel.valid : data.valid);

  // Phase value reported: prefer robust filtered window phase when active.
  // When idle or at start-up settling, hold clean locked phase (or targetPhase) instead of collapsing to 0 ns.
  const float targetPhase = dpll::getTargetPhase();
  const float holdPhase = (s_holdPhaseNs != 0.0f) ? s_holdPhaseNs : targetPhase;
  float currentPhaseNs = holdPhase;
  if (isPhaseValid) {
    if (s_haveFilteredPhase) {
      currentPhaseNs = s_latestFilteredPhaseNs;
      // Update hold phase ONLY when signal is healthy and sane (exclude wild dying spikes > 3000 ns).
      // When locked, also reject sudden large jumps (> 600 ns) from corrupting the hold phase.
      bool saneHold = (fabsf(currentPhaseNs) < 3000.0f);
      if (s_dpllState == STATE_LOCKED && s_holdPhaseNs != 0.0f) {
        if (fabsf(currentPhaseNs - s_holdPhaseNs) > 600.0f) {
          saneHold = false;
        }
      }
      if (saneHold) {
        s_holdPhaseNs = currentPhaseNs;
      }
    } else {
      // At pulse onset while filter window is settling, hold clean phase to shield telemetry
      currentPhaseNs = holdPhase;
    }
  } else {
    currentPhaseNs = holdPhase;
  }

  dpllStatusData status;
  // LockStatus: 0=NO_REF, 1=WAIT_ZCD/ACQUIRING, 2=TRACK, 3=LOCK, 4=MANUAL/OPEN_LOOP
  const bool refOk  = useGoertzel ? gTel.refValid     : data.refValid;
  const bool zcdOk  = useGoertzel ? gTel.currentValid : data.zcdPresent;
  if (dpll::getManualMode()) {
    status.LockStatus = 4;
  } else if (!refOk) {
    status.LockStatus = 0;
  } else if (!isSignalActive || !zcdOk) {
    status.LockStatus = 1;
  } else if (s_dpllState == STATE_LOCKED) {
    status.LockStatus = 3;
  } else {
    status.LockStatus = 2;
  }
  status.ReferenceFrequencyHz = useGoertzel ? gTel.driveFreqHz : data.frequencyHz;
  status.PhaseError_ns        = currentPhaseNs;
  status.DACVoltage_V         = currentDacV;
  status.CurrentMagnitude_mA  = goertzel_capture::getMetrics().currentAmpA * 1000.0f; // Peak current in mA
  status.PhaseStale           = isPhaseValid ? 0 : 1;

  static uint32_t s_lastEepromCheck = 0;
  static uint8_t s_eepromStatus = 0;
  if (nowMs - s_lastEepromCheck >= 1000U || s_lastEepromCheck == 0)
  {
    s_lastEepromCheck = nowMs;
    s_eepromStatus = eeprom::isConnected() ? 1 : 0;
  }
  status.EepromStatus = s_eepromStatus;
  uint8_t ddsSt = (uint8_t)dds::getStatus(data.refValid ? data.frequencyHz : 0.0f);
  if (dpll::getGeneratorSource() == dpll::GENERATOR_SOURCE_DDS)
  {
    ddsSt |= 0x80; // Bit 7 set indicates DDS is active generator source
  }
  if (dpll::getTrackingDirection() == dpll::TRACKING_DIR_INVERTED)
  {
    ddsSt |= 0x40; // Bit 6 set indicates tracking direction is INVERTED (diagnostic)
  }
  status.DdsStatus = ddsSt;

  com::sendPacket(OPCODE_STREAM_DPLL_STATUS, 0, (uint8_t *)&status, sizeof(status));
}
// ---------------------------------------------------------------------------
// Lock history. The last windows of every sonication pulse are garbage (ZCD
// dies, phase swings by microseconds). Tracking the "locked centre" with the
// latest sample therefore stored a corrupted DAC value that was reused as the
// restart point of the next pulse. We keep a short history of trusted LOCKED
// outputs and, on signal loss, commit a value that is at least
// kLockHistGuardMs older than the newest sample.
// ---------------------------------------------------------------------------
namespace {
constexpr uint8_t  kLockHistSize    = 32;
constexpr uint32_t kLockHistGuardMs = 20;
struct LockSample { uint32_t ms; float v; float phaseNs; };
LockSample s_lockHist[kLockHistSize];
uint8_t    s_lockHistCount = 0;
uint8_t    s_lockHistHead  = 0; // next write index

void lockHistClear() { s_lockHistCount = 0; s_lockHistHead = 0; }

void lockHistPush(uint32_t ms, float v, float phaseNs)
{
  s_lockHist[s_lockHistHead] = { ms, v, phaseNs };
  s_lockHistHead = (uint8_t)((s_lockHistHead + 1) % kLockHistSize);
  if (s_lockHistCount < kLockHistSize) s_lockHistCount++;
}

// Pick newest entry that is >= guard older than the newest one; fall back to
// the oldest stored entry. Requires at least 1 sample.
bool lockHistPick(float &v, float &phaseNs)
{
  if (s_lockHistCount == 0) return false;
  const uint8_t newestIdx = (uint8_t)((s_lockHistHead + kLockHistSize - 1) % kLockHistSize);
  const uint32_t newestMs = s_lockHist[newestIdx].ms;
  uint8_t idx = newestIdx;
  for (uint8_t i = 0; i < s_lockHistCount; i++) {
    idx = (uint8_t)((newestIdx + kLockHistSize - i) % kLockHistSize);
    if ((uint32_t)(newestMs - s_lockHist[idx].ms) >= kLockHistGuardMs) {
      v = s_lockHist[idx].v;
      phaseNs = s_lockHist[idx].phaseNs;
      return true;
    }
  }
  v = s_lockHist[idx].v; // oldest entry
  phaseNs = s_lockHist[idx].phaseNs;
  return true;
}
} // namespace

void processDPLL()
{
  // --- DPLL State Machine & Control Loop ---
  // Sequence per cycle:
  //   1. Wait loopPeriodMs for system & transducer settling.
  //   2. Read fresh phase data from phase_capture.
  //   3. Handle state transitions: NO_SIGNAL -> ACQUIRING -> TRACKING -> LOCKED.
  //   4. Execute PI controller update and apply DAC voltage.
  //   5. Record timestamp for next settling window.

  static uint32_t lastDacUpdate = 0;
  static bool firstRun = true;
  static uint32_t lockHoldCount = 0;
  static uint32_t unlockHoldCount = 0;
  static uint32_t railClampCount = 0;
  static uint32_t trackCycles = 0;
  static uint32_t s_lastLockMs = 0;
  // Number of windows to ignore right after a pulse starts. Allows acoustic
  // ring-up under viscous / swab loading to settle before active PI steering.
  static uint32_t settleCycles = 0;
  static uint8_t  glitchSkipCount = 0;
  // Lock-independent protection / park bookkeeping.
  static float    s_lastGoodPhase = 0.0f; // last window phase accepted into the PI
  static uint8_t  s_goodCount = 0;        // accepted PI updates in this pulse
  static float    s_parkV = 0.0f;         // clean end-of-pulse locked output
  static bool     s_haveParkV = false;
  static bool     s_lockedThisPulse = false;
  static uint8_t  lockMissCount = 0;

  // Restart / park value: clean steady locked centre, else clean end-of-pulse
  // value, else the supplied fallback. All candidate values are bounded by
  // the configured limits.
  auto restartValue = [&](float fallbackV) -> float {
    float candidate = fallbackV;
    if (dpll::haveLockedCenter()) {
      candidate = dpll::getLockedCenterV();
    } else if (dpll::getSignalLossBehavior() == dpll::SIGNAL_LOSS_FREEZE && !dpll::isFreezeTimedOut()) {
      candidate = dpll::isFrequencyGenerator()
                ? dpll::lastFrequency()
                : dpll::lastVoltage();
    } else {
      s_haveParkV = false;
      candidate = dpll::isFrequencyGenerator()
                ? dpll::getDdsCenterFreq()
                : dpll::getCenterVoltage();
    }

    if (dpll::isFrequencyGenerator()) {
      const float minF = dpll::getDdsMinFreq();
      const float maxF = dpll::getDdsMaxFreq();
      if (candidate < minF || candidate > maxF) {
        return dpll::getDdsCenterFreq();
      }
    } else {
      const float centerV = dpll::getCenterVoltage();
      if (candidate < 0.20f || candidate > 3.10f || fabsf(candidate - centerV) > 0.80f) {
        return centerV;
      }
    }
    return candidate;
  };

  uint32_t nowMs = millis();

  if (output_interlock::isShutdown()) {
    s_dpllState = STATE_NO_SIGNAL;
    s_haveFilteredPhase = false;
    digitalWriteFast(LOCK_INDICATOR_LED_PN, LOW);
    lastDacUpdate = nowMs;
    return;
  }
  if (isBodeSweepActive()) {
    lastDacUpdate = nowMs;
    return;
  }

  if (firstRun) {
    phase_capture::clearWindowData();
    lastDacUpdate = nowMs;
    firstRun = false;
    return;
  }

  // Wait until settling window expires
  if (nowMs - lastDacUpdate < dpll::getLoopPeriodMs()) {
    return;
  }

  // Use the actual elapsed time rather than assuming the scheduler hit the
  // configured period exactly. This keeps I/D scaling correct under jitter.
  float dt = static_cast<float>(nowMs - lastDacUpdate) * 0.001f;
  phase_capture::CaptureData data = phase_capture::getData();
  s_latestCaptureData = data;
  phase_capture::PhaseWindowData window{};
  if (s_phaseSource == PHASE_SOURCE_ZCD) window = phase_capture::consumeWindowData();
  const float kLockThr = dpll::getLockThresholdNs();

  // Signal validation based on selected measurement source
  const goertzel_capture::GoertzelMetrics gMetrics = goertzel_capture::getMetrics();
  bool signalValid = false;
  float activePhaseNs = 0.0f;

  if (s_phaseSource == PHASE_SOURCE_GOERTZEL) {
    signalValid   = gMetrics.valid;
    activePhaseNs = gMetrics.phaseDiffNs;
  } else {
    signalValid   = data.valid;
    activePhaseNs = (window.phaseComputed && window.sampleCount >= 2) ? window.phaseDiffNs : data.phaseDiffNs;
  }

  // Manual override: loop disengaged, but still update filtered phase for live telemetry
  if (dpll::getManualMode()) {
    digitalWriteFast(LOCK_INDICATOR_LED_PN, LOW);
    if (signalValid) {
      s_latestFilteredPhaseNs = activePhaseNs;
      s_haveFilteredPhase = true;
    } else {
      s_haveFilteredPhase = false;
    }
    phase_capture::clearWindowData();
    lastDacUpdate = millis();
    return;
  }

  // Check signal presence
  if (!signalValid) {
    const bool wasActive = (s_dpllState != STATE_NO_SIGNAL);
    s_dpllState = STATE_NO_SIGNAL;
    glitchSkipCount = 0;
    if (wasActive) {
      // Commit clean locked centre and locked phase guarded against the dying pulse-end transient.
      float cleanV;
      float cleanPhase;
      if (s_lockedThisPulse && lockHistPick(cleanV, cleanPhase)) {
        s_holdPhaseNs = cleanPhase;
        s_lastGoodPhase = cleanPhase;

        bool isSane = false;
        if (dpll::isFrequencyGenerator()) {
          isSane = (cleanV >= dpll::getDdsMinFreq() && cleanV <= dpll::getDdsMaxFreq());
        } else {
          isSane = (cleanV >= 0.20f && cleanV <= 3.10f && fabsf(cleanV - dpll::getCenterVoltage()) <= 0.80f);
        }

        if (isSane) {
          s_parkV = cleanV;
          s_haveParkV = true;
          dpll::setLockedCenter(cleanV);
        } else {
          s_haveParkV = false;
          dpll::clearLockedCenter();
        }
      } else if (!dpll::haveLockedCenter() && dpll::getSignalLossBehavior() != dpll::SIGNAL_LOSS_FREEZE) {
        // Only reset if not in FREEZE mode and no valid lock memory exists
        s_haveParkV = false;
        dpll::clearLockedCenter();
        dpll::reset();
        s_holdPhaseNs = dpll::getTargetPhase();
        s_lastGoodPhase = dpll::getTargetPhase();
      }
      lockHistClear();
    }
    s_haveFilteredPhase = false;
    s_goodCount = 0;
    lockMissCount = 0;
    s_lockedThisPulse = false;
    if (nowMs - s_lastLockMs >= 500U) {
      digitalWriteFast(LOCK_INDICATOR_LED_PN, LOW);
    }
    lockHoldCount = 0;
    unlockHoldCount = 0;
    railClampCount = 0;
    trackCycles = 0;

    const bool wasTimedOut = dpll::isFreezeTimedOut();
    dpll::tickSignalAbsent(nowMs);
    if (!wasTimedOut && dpll::isFreezeTimedOut()) {
      s_haveParkV = false;
      s_holdPhaseNs = dpll::getTargetPhase();
      s_lastGoodPhase = dpll::getTargetPhase();
      DebugPort.printf("[DPLL] Lock memory expired (> %u ms absent) -> Reset to center\n",
                       dpll::getLockMemoryTimeoutMs());
    }

    switch (dpll::getSignalLossBehavior())
    {
      case dpll::SIGNAL_LOSS_CENTER:
        dpll::reset();       // DAC -> centerVoltage / Freq -> centerFreq, clear integral
        dpll::enable(false);
        break;
      case dpll::SIGNAL_LOSS_ZERO:
        dpll::shutdown();    // DAC -> 0 V / Mute generator
        break;
      case dpll::SIGNAL_LOSS_FREEZE:
      default:
        // Park only on the loss transition. Prefer the guarded TRACK/LOCK
        // checkpoint over an old lock, so partial correction survives pulses.
        if (wasActive && !dpll::parkFrequencyTracking() &&
            dpll::haveLockedCenter() && s_haveParkV && !dpll::isFreezeTimedOut()) {
          const float parkV = restartValue(dpll::getCenterVoltage());
          if (dpll::isFrequencyGenerator()) {
            dpll::restartAtFrequency(parkV);
          } else {
            dpll::restartAtVoltage(parkV);
          }
        }
        dpll::enable(false); // Hold last output voltage / frequency (or center if timed out)
        break;
    }
    phase_capture::clearWindowData();
    phase_capture::resetFilterState(); // Prepare filter for immediate acceptance on next pulse
    lastDacUpdate = millis();
    return;
  }

  // State Transition & Re-acquisition logic
  if (s_dpllState == STATE_NO_SIGNAL) {
    if (dpll::getSignalLossBehavior() == dpll::SIGNAL_LOSS_CENTER ||
        dpll::isFreezeTimedOut() ||
        (dpll::getSignalLossBehavior() != dpll::SIGNAL_LOSS_FREEZE && !dpll::haveLockedCenter())) {
      dpll::reset();
      DebugPort.printf("[DPLL] Re-acquire: reset to center\n");
    } else {
      // Resume with a valid tracking checkpoint first; otherwise use the old
      // locked/held value. Only fresh feedback can resume the control loop.
      if (dpll::isFrequencyGenerator()) {
        const bool resumed = dpll::resumeFrequencyTracking();
        if (!resumed) dpll::restartAtFrequency(restartValue(dpll::lastFrequency()));
        DebugPort.printf("[DPLL] Re-acquire: %.1f Hz (%s)\n",
                         dpll::lastFrequency(), resumed ? "tracking checkpoint" : "locked/held or center");
      } else {
        float resumeV = restartValue(dpll::lastVoltage());
        dpll::restartAtVoltage(resumeV);
        DebugPort.printf("[DPLL] Re-acquire: resume at %.3f V (Freq: %.1f Hz)\n", resumeV, data.frequencyHz);
      }
    }
    settleCycles = 0;
    glitchSkipCount = 0;
    s_goodCount = 0;
    lockMissCount = 0;
    s_lockedThisPulse = false;
    lockHistClear();
    s_dpllState = STATE_TRACKING;
    lockHoldCount = 0;
    unlockHoldCount = 0;
    railClampCount = 0;
    trackCycles = 0;
    s_haveFilteredPhase = false;
    phase_capture::resetFilterState();
  }

  // Signal is valid
  dpll::tickSignalAbsent(0); // Clear absent / freeze-timeout state

  // Ignore the start-up transient windows of each pulse (no PID update).
  // Transducer acoustic ring-up: wait ~15-20 ms regardless of loop period.
  const uint32_t maxSettleCycles = (dpll::getLoopPeriodMs() >= 20U) ? 1U :
                                   ((20U + dpll::getLoopPeriodMs() - 1U) / dpll::getLoopPeriodMs());
  if (settleCycles < maxSettleCycles) {
    settleCycles++;
    phase_capture::clearWindowData();
    lastDacUpdate = millis();
    return;
  }

  // Window confidence filtering:
  // Bypass window rejection at the start of a pulse (trackCycles < 2) so the DPLL
  // immediately begins tracking without wasting 40-60 ms of a 450 ms sonication pulse.
  bool pulseStart = (trackCycles < 2);
  float filteredPhaseNs = activePhaseNs;
  bool usedFallback = false;

  if (s_phaseSource == PHASE_SOURCE_GOERTZEL) {
    filteredPhaseNs = gMetrics.phaseDiffNs;
    usedFallback = false; // Goertzel is already a robust single-bin DFT with Hann windowing
  } else if (!window.trustworthy) {
    // The strict filter rejected this window. Previously this froze the loop
    // for the whole sonication pulse (the frequency never moved). Instead fall
    // back to the best available estimate, bounded to a sane range, so the
    // PID keeps tracking. Lock is never declared from a fallback window.
    const float halfPeriodNs = (data.frequencyHz > 1.0f) ? (0.5e9f / data.frequencyHz) : 15000.0f;
    float fb = window.phaseComputed ? window.phaseDiffNs : data.phaseDiffNs;
    const bool usable = (window.sampleCount >= 2) &&
                        fabsf(fb) < (0.8f * halfPeriodNs);
    static uint32_t lastFilterLogMs = 0;
    if (nowMs - lastFilterLogMs >= 500U) {
      lastFilterLogMs = nowMs;
      DebugPort.printf("[DPLL FILTER FALLBACK] N=%u accepted=%u outlier=%.1f%% noise=%.2f deg slope=%.2f deg/ms%s%s phase=%.0f ns %s\n",
                       window.sampleCount,
                       window.acceptedCount,
                       window.outlierRatio * 100.0f,
                       window.noiseMadDeg,
                       window.slopeDegPerMs,
                       window.largeShift ? " LARGE_SHIFT" : "",
                       window.overflow ? " OVERFLOW" : "",
                       fb,
                       usable ? "USED" : "SKIPPED");
    }
    if (!usable) {
      if (s_dpllState == STATE_LOCKED) {
        unlockHoldCount++;
        if (unlockHoldCount >= 3) {
          s_dpllState = STATE_TRACKING;
          if (nowMs - s_lastLockMs >= 500U) {
            digitalWriteFast(LOCK_INDICATOR_LED_PN, LOW);
          }
          lockHoldCount = 0;
        }
      }
      // A skipped window neither counts towards nor resets the lock hold.
      phase_capture::clearWindowData();
      lastDacUpdate = millis();
      return;
    }
    filteredPhaseNs = fb;
    usedFallback = true;
  }
  (void)pulseStart;

  // Pulse-end glitch guard: when using fallback ZCD windows or Goertzel mode,
  // reject sudden large single-frame phase jumps (e.g. dying-pulse ringdown when
  // sonication turns OFF mid-block while current amplitude is still >= threshold).
  // Genuine sustained steps will be accepted once glitchSkipCount reaches 4.
  if (usedFallback || s_phaseSource == PHASE_SOURCE_GOERTZEL)
  {
    const bool haveGood = (s_goodCount >= 2);
    const float kMinLockJump = (s_phaseSource == PHASE_SOURCE_GOERTZEL) ? 1000.0f : 600.0f;
    const float kMinTrackJump = (s_phaseSource == PHASE_SOURCE_GOERTZEL) ? 1500.0f : 1000.0f;
    const float kJumpThr = (s_dpllState == STATE_LOCKED)
                         ? fmaxf(1.5f * kLockThr, kMinLockJump)
                         : fmaxf(2.0f * kLockThr, kMinTrackJump);
    bool glitch = false;
    if (haveGood) {
      glitch = fabsf(filteredPhaseNs - s_lastGoodPhase) > kJumpThr;
    }
    if (glitch && glitchSkipCount < 4) {
      glitchSkipCount++;
      phase_capture::clearWindowData();
      lastDacUpdate = millis();
      return;
    }
    glitchSkipCount = 0;
  } else {
    glitchSkipCount = 0;
  }

  // Run PI controller update (Continuous Incremental Tracker)
  dpll::enable(true);
  float controlOutput = dpll::update(filteredPhaseNs, dt);
  trackCycles++;
  s_lastGoodPhase = filteredPhaseNs;
  s_latestFilteredPhaseNs = filteredPhaseNs;
  s_haveFilteredPhase = true;
  if (s_goodCount < 255) s_goodCount++;
  if (s_dpllState == STATE_LOCKED && !usedFallback) {
    lockHistPush(nowMs, controlOutput, filteredPhaseNs); // Only record verified locked operating points
  }

  // Check if controller is pinned to rails:
  // In DAC mode: check 0.05 V - 3.25 V
  // In Frequency mode: check within 5 Hz of [minFreq, maxFreq]
  bool isRailed = false;
  if (dpll::isFrequencyGenerator()) {
    float currF = controlOutput;
    float minF  = dpll::getDdsMinFreq();
    float maxF  = dpll::getDdsMaxFreq();
    if (currF <= (minF + 5.0f) || currF >= (maxF - 5.0f)) {
      isRailed = true;
    }
  } else {
    float currV = dac::lastRaw() * (3.3f / 4095.0f);
    if (currV <= 0.05f || currV >= 3.25f) {
      isRailed = true;
    }
  }

  if (isRailed) {
    railClampCount++;
  } else {
    railClampCount = 0;
    if (!usedFallback) dpll::recordFrequencyTracking(nowMs);
  }

  // Rail Clamping: dpll::update() already clamps within limits with anti-windup.
  // Do NOT reset to center mid-way — allow continuous smooth tracking!
  static uint32_t lastRailWarnMs = 0;
  if (isRailed) {
    if (nowMs - lastRailWarnMs >= 1000U) {
      lastRailWarnMs = nowMs;
      DebugPort.printf("[DPLL RAIL] Pinned to %s rail limit!\n",
                       dpll::isFrequencyGenerator() ? "Frequency" : "DAC Voltage");
    }
  }

  // Check Lock Condition with hysteresis / debounce
  const float phaseErr = fabsf(filteredPhaseNs - dpll::getTargetPhase());
  const bool withinLockWindow = (phaseErr <= kLockThr) && !usedFallback;

  if (s_dpllState == STATE_LOCKED) {
    // Already LOCKED: require 3 consecutive cycles outside threshold before dropping lock.
    // Isolated single-cycle noise glitches or fallback windows do NOT cause lock loss or LED flicker.
    // Hysteresis: once locked, stay locked until error exceeds 2x lock threshold.
    const bool withinKeepWindow = (phaseErr <= kLockThr * 2.0f);
    if (!withinKeepWindow && (!usedFallback || phaseErr > (kLockThr * 3.0f))) {
      unlockHoldCount++;
      if (unlockHoldCount >= 3) {
        s_dpllState = STATE_TRACKING;
        lockHoldCount = 0;
        unlockHoldCount = 0;
        DebugPort.printf("[DPLL UNLOCKED] Phase Error = %.1f ns (target=%.1f, thr=%.1f)\n",
                         filteredPhaseNs, dpll::getTargetPhase(), kLockThr);
      }
    } else {
      unlockHoldCount = 0;
    }
  } else {
    // Currently TRACKING: require lockHoldCycles consecutive cycles within lock threshold
    unlockHoldCount = 0;
    if (withinLockWindow) {
      lockMissCount = 0;
      lockHoldCount++;
      const uint32_t configuredHold = dpll::getLockHoldCycles();
      const uint32_t minHold = (dpll::getLoopPeriodMs() >= 20U) ? 1U : 2U;
      const uint32_t holdNeed = (configuredHold < minHold) ? minHold : configuredHold;
      if (lockHoldCount >= holdNeed) {
        s_dpllState = STATE_LOCKED;
        s_lockedThisPulse = true;
        if (dpll::isFrequencyGenerator()) {
          DebugPort.printf("[DPLL LOCKED] Freq = %.1f Hz | Phase = %.1f ns\n",
                           controlOutput, filteredPhaseNs);
        } else {
          DebugPort.printf("[DPLL LOCKED] DAC = %.3f V | Freq = %.1f Hz | Phase = %.1f ns\n",
                           controlOutput, data.frequencyHz, filteredPhaseNs);
        }
        dpll::setLockedCenter(controlOutput);
      }
    } else {
      // Tolerate one isolated out-of-window cycle.
      if (++lockMissCount >= 2) {
        lockHoldCount = 0;
        lockMissCount = 0;
      }
    }
  }

  {
    static uint32_t lastDiagMs = 0;
    if (nowMs - lastDiagMs >= 500U) {
      lastDiagMs = nowMs;
      DebugPort.printf("[DPLL DIAG] win=%.0f ns tgt=%.0f thr=%.0f hold=%u/%u %s%s\n",
                       filteredPhaseNs, dpll::getTargetPhase(), kLockThr,
                       (unsigned)lockHoldCount, (unsigned)dpll::getLockHoldCycles(),
                       s_dpllState == STATE_LOCKED ? "LOCKED" : "TRACK",
                       usedFallback ? " fallback" : "");
    }
  }

  // Update hardware lock indicator LED (active high with 500 ms pulse-stretcher)
  if (s_dpllState == STATE_LOCKED) {
    s_lastLockMs = nowMs;
    digitalWriteFast(LOCK_INDICATOR_LED_PN, HIGH);
  } else if (nowMs - s_lastLockMs >= 500U) {
    digitalWriteFast(LOCK_INDICATOR_LED_PN, LOW);
  }

  phase_capture::clearWindowData();
  lastDacUpdate = millis();
}
// Parse and execute one full command line (already trimmed).
void handleDebugCommand(const String &cmd)
{
  int sp = cmd.indexOf(' ');
  String name = (sp < 0) ? cmd : cmd.substring(0, sp);
  String arg = (sp < 0) ? "" : cmd.substring(sp + 1);
  name.trim();
  arg.trim();

  if (name == "help" || name == "?")
  {
    DebugPort.println(F("Commands:"));
    DebugPort.println(F("  dac <volt>    : manual DAC voltage (0.0-3.3), disables loop"));
    DebugPort.println(F("  kp <val>      : set proportional gain (V/ns)"));
    DebugPort.println(F("  ki <val>      : set integral gain (V/ns/s)"));
    DebugPort.println(F("  kd <val>      : set derivative gain (V/ns/s)"));
    DebugPort.println(F("  center <volt> : set center voltage"));
    DebugPort.println(F("  target <ns>   : set lock delay (ns)"));
    DebugPort.println(F("  shutdown      : abort sonication/sweep and mute PWM until run"));
    DebugPort.println(F("  slew <V/s>    : set max DAC slew rate (V/s)"));
    DebugPort.println(F("  loop <ms>     : set control loop period (ms)"));
    DebugPort.println(F("  gain          : show current gains"));
    DebugPort.println(F("  reset         : clear integrator, restart from center"));
    DebugPort.println(F("  run           : re-enable control loop"));
    DebugPort.println(F("  loss <0|1|2>  : signal-loss DAC behaviour: 0=freeze 1=center 2=zero"));
    DebugPort.println(F("  timeout <ms>  : lock memory expiry (ms, 0=never). Default 5000"));
    DebugPort.println(F("  eeprom        : status, test, save, load, reset, read <addr>, write <addr> <val>, dump <addr> [len]"));
    DebugPort.println(F("  dds           : status, freq <Hz>, clock [idx|preset], on, off, wave <sine|triangle|square>"));
    DebugPort.println(F("  mco [preset]  : select DDS MCLK clock preset (resolution & stability: 8mhz, 4mhz, 2mhz, 1.6mhz, 16mhz)"));
    DebugPort.println(F("  source <pwm> : PA8 PWM reference generator"));
    DebugPort.println(F("  ddsfreq <hz>  : set DDS center frequency"));
    DebugPort.println(F("  ddsrange <min> <max> : set DDS tracking limits (Hz)"));
    DebugPort.println(F("  edge [ref 0..1] [zcd 0..1] : set capture edge polarity (0=rising, 1=falling)"));
    DebugPort.println(F("  phasesrc <zcd|goertzel> : select phase measurement source (ZCD PA0/PA1 vs Goertzel PC4/PA7)"));
    DebugPort.println(F("  snap          : print snapshot summary of PC4 analog waveform"));
  }
  else if (name == "dac")
  {
    DebugPort.println(F("ERR: DAC generator unavailable; reference output is PA8 PWM."));
  }
  else if (name == "kp")
  {
    float v = arg.toFloat();
    dpll::setGains(v, dpll::getKi());
    DebugPort.printf("Kp = %.5f V/ns\n", v);
  }
  else if (name == "ki")
  {
    float v = arg.toFloat();
    dpll::setGains(dpll::getKp(), v);
    DebugPort.printf("Ki = %.5f V/ns/s\n", v);
  }
  else if (name == "kd")
  {
    float v = arg.toFloat();
    dpll::setKd(v);
    DebugPort.printf("Kd = %.5f V/ns/s\n", v);
  }
  else if (name == "center")
  {
    float v = arg.toFloat();
    if (v >= 0.0f && v <= 3.3f)
    {
      dpll::begin(v, dpll::getKp(), dpll::getKi(), dpll::getKd());
      DebugPort.printf("Center = %.2f V\n", v);
    }
    else
    {
      DebugPort.println("ERR: out of range (0.0 - 3.3 V)");
    }
  }
  else if (name == "target")
  {
    const char *input = arg.c_str();
    char *end;
    const float v = strtof(input, &end);
    if (end != input && *end == '\0' && isfinite(v)) {
      dpll::setTargetPhase(v);
      DebugPort.printf("Target phase = %.1f ns\n", v);
    } else {
      DebugPort.println(F("ERR: target must be a finite number."));
    }
  }
  else if (name == "gain")
  {
    DebugPort.printf("Kp=%.6f V/ns | Ki=%.6f V/ns/s | Kd=%.6f V/ns/s | center=%.2f V | target=%.1f ns | dir=%s | slew=%.1f V/s | manual=%s | loop=%u ms | thr=%.0f ns | hold=%u | timeout=%u ms | stream=%u ms | lockedV=%.3f V%s | loss=%u\n",
                  dpll::getKp(), dpll::getKi(), dpll::getKd(), dpll::getCenterVoltage(),
                  dpll::getTargetPhase(),
                  dpll::getTrackingDirection() == dpll::TRACKING_DIR_INVERTED ? "INVERTED" : "NORMAL",
                  dpll::getMaxSlew(), dpll::getManualMode() ? "yes" : "no",
                  dpll::getLoopPeriodMs(), dpll::getLockThresholdNs(),
                  dpll::getLockHoldCycles(), dpll::getLockMemoryTimeoutMs(),
                  dpll::getStreamPeriodMs(),
                  dpll::getLockedCenterV(),
                  dpll::haveLockedCenter() ? "" : " (default)",
                  (uint8_t)dpll::getSignalLossBehavior());
  }
  else if (name == "slew")
  {
    float v = arg.toFloat();
    if (v > 0.0f)
    {
      dpll::setMaxSlew(v);
      DebugPort.printf("Max slew = %.1f V/s\n", v);
    }
    else
    {
      DebugPort.println("ERR: slew must be > 0 (V/s)");
    }
  }
  else if (name == "loop")
  {
    int v = arg.toInt();
    if (v >= 1 && v <= 1000)
    {
      dpll::setLoopPeriodMs((uint32_t)v);
      DebugPort.printf("Loop period = %u ms\n", dpll::getLoopPeriodMs());
    }
    else
    {
      DebugPort.println("ERR: loop period must be 1-1000 ms");
    }
  }
  else if (name == "reset")
  {
    dpll::setManualMode(false);
    dpll::reset();
    dpll::enable(true);
    DebugPort.println(output_interlock::isShutdown() ? F("Controller reset; shutdown stays active until run.")
                                                       : F("Controller reset to center; loop enabled."));
  }
  else if (name == "run")
  {
    resumeClosedLoop();
    DebugPort.println("Control loop enabled (closed-loop DPLL tracking active)");
  }
  else if (name == "shutdown")
  {
    shutdownOutputs();
    DebugPort.println(F("Outputs shut down; use 'run' to resume."));
  }
  else if (name == "stop" || name == "manual")
  {
    dpll::setManualMode(true);
    dpll::enable(false);
    DebugPort.println("Control loop disabled (open-loop fixed test mode active)");
  }
  else if (name == "fixed" || name == "test")
  {
    float f = arg.toFloat();
    if (dma_sqw::isSupportedFrequency(f))
    {
      dpll::manualSetFreq(f);
      DebugPort.printf("Fixed test frequency set to %.2f Hz (loop disabled)\n", f);
    }
    else
    {
      DebugPort.println("ERR: Frequency must be 1000 - 100000 Hz");
    }
  }
  else if (name == "loss")
  {
    int v = arg.toInt();
    if (v >= 0 && v <= 2)
    {
      dpll::setSignalLossBehavior((dpll::SignalLossBehavior)v);
      const char* names[] = {"freeze", "center", "zero"};
      DebugPort.printf("Signal-loss behaviour = %s\n", names[v]);
    }
    else
    {
      DebugPort.println("ERR: loss must be 0=freeze 1=center 2=zero");
    }
  }
  else if (name == "timeout")
  {
    if (arg.length() == 0)
    {
      DebugPort.printf("Lock memory timeout = %u ms%s\n",
                       dpll::getLockMemoryTimeoutMs(),
                       dpll::getLockMemoryTimeoutMs() == 0 ? " (never expire)" : "");
    }
    else
    {
      uint32_t v = (uint32_t)arg.toInt();
      dpll::setLockMemoryTimeoutMs(v);
      DebugPort.printf("Lock memory timeout = %u ms%s\n", v,
                       v == 0 ? " (never expire)" : "");
    }
  }
  else if (name == "led")
  {
    if (arg == "on" || arg == "1")
    {
      digitalWriteFast(LOCK_INDICATOR_LED_PN, HIGH);
      DebugPort.println(F("LOCK LED (PC10) set to HIGH (ON)"));
    }
    else if (arg == "off" || arg == "0")
    {
      digitalWriteFast(LOCK_INDICATOR_LED_PN, LOW);
      DebugPort.println(F("LOCK LED (PC10) set to LOW (OFF)"));
    }
    else
    {
      DebugPort.println(F("Usage: led on | led off"));
    }
  }
  else if (name == "eeprom")
  {
    int subSp = arg.indexOf(' ');
    String subCmd = (subSp < 0) ? arg : arg.substring(0, subSp);
    String subArg = (subSp < 0) ? "" : arg.substring(subSp + 1);
    subCmd.trim();
    subArg.trim();

    if (subCmd == "status" || subCmd == "")
    {
      bool connected = eeprom::isConnected();
      DebugPort.printf("EEPROM 24LC16B: %s (Capacity: %u bytes, Page: %u bytes, SCL=PB6, SDA=PB7)\n",
                       connected ? "Connected (ACK OK)" : "Disconnected / No ACK",
                       eeprom::CAPACITY_BYTES, eeprom::PAGE_SIZE);
      bool hasCfg = eeprom_config::hasValidConfig();
      DebugPort.printf("Config Status : %s\n", hasCfg ? "VALID (Saved in EEPROM)" : "DEFAULT (No valid saved config)");
      DebugPort.printf("MCO Clock Set : %s (%u Hz, Res: %.6f Hz)\n",
                       dds::getMcoClockName(), dds::getMclkFreq(), dds::getResolution());
    }
    else if (subCmd == "test")
    {
      DebugPort.println(F("Running EEPROM self-test (non-destructive)..."));
      if (eeprom::selfTest())
      {
        DebugPort.println(F("EEPROM self-test PASSED!"));
      }
      else
      {
        DebugPort.println(F("EEPROM self-test FAILED! Check wiring, pull-ups, or address."));
      }
    }
    else if (subCmd == "read")
    {
      if (subArg.length() == 0)
      {
        DebugPort.println(F("Usage: eeprom read <addr (0-2047)>"));
      }
      else
      {
        uint16_t addr = (uint16_t)subArg.toInt();
        if (addr >= eeprom::CAPACITY_BYTES)
        {
          DebugPort.println(F("ERR: Address out of range (0-2047)"));
        }
        else
        {
          bool ok = false;
          uint8_t val = eeprom::readByte(addr, &ok);
          if (ok)
          {
            DebugPort.printf("EEPROM[0x%04X (%u)] = 0x%02X (%u)\n", addr, addr, val, val);
          }
          else
          {
            DebugPort.println(F("ERR: I2C read failed"));
          }
        }
      }
    }
    else if (subCmd == "write")
    {
      int sp2 = subArg.indexOf(' ');
      if (sp2 < 0)
      {
        DebugPort.println(F("Usage: eeprom write <addr (0-2047)> <val (0-255)>"));
      }
      else
      {
        String sAddr = subArg.substring(0, sp2);
        String sVal = subArg.substring(sp2 + 1);
        sAddr.trim();
        sVal.trim();
        uint16_t addr = (uint16_t)sAddr.toInt();
        uint8_t val = (uint8_t)sVal.toInt();
        if (addr >= eeprom::CAPACITY_BYTES)
        {
          DebugPort.println(F("ERR: Address out of range (0-2047)"));
        }
        else
        {
          if (eeprom::writeByte(addr, val))
          {
            DebugPort.printf("EEPROM[0x%04X] written 0x%02X (%u)\n", addr, val, val);
          }
          else
          {
            DebugPort.println(F("ERR: I2C write failed"));
          }
        }
      }
    }
    else if (subCmd == "dump")
    {
      uint16_t addr = 0;
      uint16_t len = 64;
      int sp2 = subArg.indexOf(' ');
      if (subArg.length() > 0)
      {
        if (sp2 >= 0)
        {
          addr = (uint16_t)subArg.substring(0, sp2).toInt();
          len = (uint16_t)subArg.substring(sp2 + 1).toInt();
        }
        else
        {
          addr = (uint16_t)subArg.toInt();
        }
      }
      if (addr >= eeprom::CAPACITY_BYTES)
      {
        addr = 0;
      }
      if (len == 0 || (uint32_t)addr + len > eeprom::CAPACITY_BYTES)
      {
        len = eeprom::CAPACITY_BYTES - addr;
      }
      if (len > 256)
      {
        len = 256;
      }

      uint8_t buf[16];
      DebugPort.printf("--- EEPROM Dump: Addr 0x%04X, Len %u ---\n", addr, len);
      for (uint16_t i = 0; i < len; i += 16)
      {
        uint16_t curAddr = addr + i;
        uint16_t chunk = ((len - i) < 16) ? (len - i) : 16;
        if (!eeprom::readBuffer(curAddr, buf, chunk))
        {
          DebugPort.println(F("ERR: Read error during dump"));
          break;
        }
        DebugPort.printf("0x%04X: ", curAddr);
        for (uint16_t b = 0; b < 16; ++b)
        {
          if (b < chunk)
          {
            DebugPort.printf("%02X ", buf[b]);
          }
          else
          {
            DebugPort.print("   ");
          }
        }
        DebugPort.print(" |");
        for (uint16_t b = 0; b < chunk; ++b)
        {
          char c = (buf[b] >= 32 && buf[b] <= 126) ? (char)buf[b] : '.';
          DebugPort.print(c);
        }
        DebugPort.println("|");
      }
    }
    else if (subCmd == "save")
    {
      if (eeprom_config::saveCurrentConfig(s_phaseSource))
      {
        DebugPort.println(F("EEPROM: Configuration successfully saved to 24LC16B!"));
      }
      else
      {
        DebugPort.println(F("ERR: Failed to save configuration to EEPROM"));
      }
    }
    else if (subCmd == "load")
    {
      if (loadEepromConfigAtRuntime())
      {
        DebugPort.println(F("EEPROM: Configuration successfully loaded and applied!"));
      }
      else
      {
        DebugPort.println(F("ERR: Failed to load configuration from EEPROM (invalid CRC or not found)"));
      }
    }
    else if (subCmd == "reset" || subCmd == "erase")
    {
      if (resetEepromConfig())
      {
        DebugPort.println(F("EEPROM: Configuration reset to factory defaults and memory erased."));
      }
      else
      {
        DebugPort.println(F("ERR: Failed to reset EEPROM configuration"));
      }
    }
    else
    {
      DebugPort.println(F("ERR: Unknown eeprom subcommand. Use: status, test, save, load, reset, read, write, dump"));
    }
  }
  else if (name == "dds")
  {
    int subSp = arg.indexOf(' ');
    String subCmd = (subSp < 0) ? arg : arg.substring(0, subSp);
    String subArg = (subSp < 0) ? "" : arg.substring(subSp + 1);
    subCmd.trim();
    subArg.trim();

    if (subCmd == "status" || subCmd == "")
    {
      DebugPort.println(F("--- AD9833 DDS Status ---"));
      dds::DdsStatus st = dds::getStatus();
      const char* stStr = (st == dds::DDS_STATUS_SIGNAL_OK) ? "SIGNAL VERIFIED ON PA0" :
                          (st == dds::DDS_STATUS_READY) ? "READY / OK (Clock & SPI Running)" : "ERROR / NOT READY";
      DebugPort.printf("Hardware  : %s\n", stStr);
      DebugPort.printf("Output    : %s\n", dds::isEnabled() ? "ENABLED (ACTIVE)" : "DISABLED (MUTED)");
      WaveformType wf = dds::getWaveform();
      const char* wfStr = (wf == SQUARE_WAVE) ? "SQUARE WAVE" : (wf == SINE_WAVE) ? "SINE WAVE" : "TRIANGLE WAVE";
      DebugPort.printf("Waveform  : %s\n", wfStr);
      DebugPort.printf("Frequency : %.4f Hz\n", dds::getFrequency());
      DebugPort.printf("MCLK Clock: %s (%u Hz)\n", dds::getMcoClockName(), dds::getMclkFreq());
      DebugPort.printf("Resolution: %.6f Hz (Step size)\n", dds::getResolution());
      DebugPort.println(F("Pins      : FSYNC=PC4, SCK=PA5, MOSI=PA7, MCLK=PA8 (MCO1)"));
    }
    else if (subCmd == "clock" || subCmd == "mco")
    {
      if (subArg.length() == 0)
      {
        DebugPort.println(F("--- AD9833 DDS MCO Clock Presets ---"));
        DebugPort.println(F("Idx | Clock Source   | MCLK Freq    | Resolution   | Stability / Characteristics"));
        DebugPort.println(F("----+----------------+--------------+--------------+---------------------------------------------"));
        for (uint8_t i = 0; i < dds::MCO_CLOCK_COUNT; ++i)
        {
          const dds::McoClockInfo &inf = dds::getMcoClockInfo((dds::McoClockSelection)i);
          bool isAct = (dds::getMcoClock() == (dds::McoClockSelection)i);
          DebugPort.printf(" %u  | %-14s | %8u Hz | %.6f Hz | %-13s %s\n",
                           i, inf.name, inf.freqHz, inf.resolutionHz, inf.stability,
                           isAct ? "[*ACTIVE*]" : "");
        }
        DebugPort.printf("Active MCO Clock : %s (%u Hz, Res: %.6f Hz)\n",
                         dds::getMcoClockName(), dds::getMclkFreq(), dds::getResolution());
        DebugPort.println(F("Usage: dds clock <0-6> or dds clock <8mhz|4mhz|2mhz|1.6mhz|16mhz>"));
      }
      else
      {
        dds::McoClockSelection sel = dds::parseMcoClock(subArg.c_str());
        if (sel < dds::MCO_CLOCK_COUNT)
        {
          dds::setMcoClock(sel);
          const dds::McoClockInfo &inf = dds::getMcoClockInfo(sel);
          DebugPort.printf("DDS MCO Clock set to: %s (%u Hz)\n", inf.name, inf.freqHz);
          DebugPort.printf("Frequency Resolution: %.6f Hz (Step size)\n", dds::getResolution());
          DebugPort.printf("Clock Characteristics: %s\n", inf.description);
          DebugPort.println(F("Hint: Use 'eeprom save' to preserve this clock setting permanently across reboots."));
        }
        else
        {
          DebugPort.println(F("ERR: Invalid clock preset. Type 'dds clock' to list all available presets."));
        }
      }
    }
    else if (subCmd == "freq")
    {
      if (subArg.length() == 0)
      {
        DebugPort.printf("DDS Frequency: %.4f Hz\n", dds::getFrequency());
      }
      else
      {
        double f = strtod(subArg.c_str(), nullptr);
        if (dma_sqw::isSupportedFrequency(static_cast<float>(f)))
        {
          dpll::setManualMode(true);
          dpll::manualSetFreq((float)f);
          DebugPort.printf("DDS Frequency set to %.4f Hz (manual mode)\n", dds::getFrequency());
        }
        else
        {
          DebugPort.println(F("ERR: Frequency out of range (1000 to 100000 Hz)"));
        }
      }
    }
    else if (subCmd == "on")
    {
      dds::enableOutput(true);
      DebugPort.println(F("DDS output ENABLED"));
    }
    else if (subCmd == "off")
    {
      dds::enableOutput(false);
      DebugPort.println(F("DDS output DISABLED (MUTED)"));
    }
    else if (subCmd == "wave")
    {
      if (subArg == "sine")
      {
        dds::setWaveform(SINE_WAVE);
        DebugPort.println(F("DDS Waveform: SINE"));
      }
      else if (subArg == "triangle")
      {
        dds::setWaveform(TRIANGLE_WAVE);
        DebugPort.println(F("DDS Waveform: TRIANGLE"));
      }
      else if (subArg == "square")
      {
        dds::setWaveform(SQUARE_WAVE);
        DebugPort.println(F("DDS Waveform: SQUARE"));
      }
      else
      {
        DebugPort.println(F("ERR: Waveform must be sine, triangle, or square"));
      }
    }
    else
    {
      DebugPort.println(F("ERR: Unknown dds subcommand. Use: status, freq <Hz>, clock [idx|preset], on, off, wave <sine|triangle|square>"));
    }
  }
  else if (name == "mco" || name == "ddsclock")
  {
    if (arg.length() == 0)
    {
      DebugPort.println(F("--- AD9833 DDS MCO Clock Presets ---"));
      DebugPort.println(F("Idx | Clock Source   | MCLK Freq    | Resolution   | Stability / Characteristics"));
      DebugPort.println(F("----+----------------+--------------+--------------+---------------------------------------------"));
      for (uint8_t i = 0; i < dds::MCO_CLOCK_COUNT; ++i)
      {
        const dds::McoClockInfo &inf = dds::getMcoClockInfo((dds::McoClockSelection)i);
        bool isAct = (dds::getMcoClock() == (dds::McoClockSelection)i);
        DebugPort.printf(" %u  | %-14s | %8u Hz | %.6f Hz | %-13s %s\n",
                         i, inf.name, inf.freqHz, inf.resolutionHz, inf.stability,
                         isAct ? "[*ACTIVE*]" : "");
      }
      DebugPort.printf("Active MCO Clock : %s (%u Hz, Res: %.6f Hz)\n",
                       dds::getMcoClockName(), dds::getMclkFreq(), dds::getResolution());
      DebugPort.println(F("Usage: mco <0-6> or mco <8mhz|4mhz|2mhz|1.6mhz|16mhz>"));
    }
    else
    {
      dds::McoClockSelection sel = dds::parseMcoClock(arg.c_str());
      if (sel < dds::MCO_CLOCK_COUNT)
      {
        dds::setMcoClock(sel);
        const dds::McoClockInfo &inf = dds::getMcoClockInfo(sel);
        DebugPort.printf("DDS MCO Clock set to: %s (%u Hz)\n", inf.name, inf.freqHz);
        DebugPort.printf("Frequency Resolution: %.6f Hz (Step size)\n", dds::getResolution());
        DebugPort.printf("Clock Characteristics: %s\n", inf.description);
        DebugPort.println(F("Hint: Use 'eeprom save' to preserve this clock setting permanently across reboots."));
      }
      else
      {
        DebugPort.println(F("ERR: Invalid clock preset. Type 'mco' to list all available presets."));
      }
    }
  }
  else if (name == "source")
  {
    if (arg.length() == 0)
    {
      const char* srcName = "DAC (CD4046 VCO)";
      if (dpll::getGeneratorSource() == dpll::GENERATOR_SOURCE_DDS) srcName = "DDS (AD9833)";
      else if (dpll::getGeneratorSource() == dpll::GENERATOR_SOURCE_PWM_DITHER) srcName = "PWM Dither (TIM1 PA8)";
      DebugPort.printf("Generator Source: %s\n", srcName);
    }
    else if (arg == "pwm" || arg == "dither" || arg == "sqw" || arg == "2")
    {
      dpll::setGeneratorSource(dpll::GENERATOR_SOURCE_PWM_DITHER);
      DebugPort.println(F("Generator Source set to PWM Dither (TIM1 PA8). Jumper PA8->Driver & PA8->PA0 (REF)!"));
    }
    else if (arg == "dds" || arg == "1")
    {
      dpll::setGeneratorSource(dpll::GENERATOR_SOURCE_DDS);
      DebugPort.println(F("DDS unavailable; using PA8 PWM."));
    }
    else if (arg == "dac" || arg == "0")
    {
      DebugPort.println(F("ERR: DAC generator unavailable; reference output is PA8 PWM."));
    }
    else
    {
      DebugPort.println(F("ERR: Invalid source. Use 'pwm'."));
    }
  }
  else if (name == "sqw" || name == "pwmdither")
  {
    String subCmd = arg;
    String subArg = "";
    int spaceIdx = arg.indexOf(' ');
    if (spaceIdx > 0)
    {
      subCmd = arg.substring(0, spaceIdx);
      subArg = arg.substring(spaceIdx + 1);
    }
    subCmd.toLowerCase();
    subArg.trim();

    if (subCmd == "status" || subCmd == "")
    {
      DebugPort.println(F("--- STM32 TIM1 PWM DMA Dithering Status ---"));
      DebugPort.printf("Hardware  : TIM1_CH1 on PA8, DMA2 Stream 5 Channel 6\n");
      DebugPort.printf("Output    : %s\n", dma_sqw::isOutputEnabled() ? "ENABLED (ACTIVE)" : "DISABLED (MUTED)");
      DebugPort.printf("Active Src: %s\n", (dpll::getGeneratorSource() == dpll::GENERATOR_SOURCE_PWM_DITHER) ? "YES (ACTIVE TRACKER)" : "NO");
      DebugPort.printf("Frequency : %.2f Hz\n", dma_sqw::getFrequency());
      DebugPort.printf("Resolution: %.4f Hz (at %.0f Hz)\n", dma_sqw::getResolution(dma_sqw::getFrequency()), dma_sqw::getFrequency());
      DebugPort.printf("Dither Buf: %u entries (168 MHz APB2 timer clock, adaptive PSC)\n", dma_sqw::N_BUF);
    }
    else if (subCmd == "freq")
    {
      float f = subArg.toFloat();
      if (dma_sqw::isSupportedFrequency(f))
      {
        dpll::manualSetFreq(f);
        DebugPort.printf("PWM Dither Frequency manually set to: %.2f Hz (Loop paused)\n", f);
      }
      else
      {
        DebugPort.println(F("ERR: Frequency must be between 1000 and 100000 Hz."));
      }
    }
    else if (subCmd == "on")
    {
      dma_sqw::enableOutput(true);
      DebugPort.println(dma_sqw::isOutputEnabled() ? F("PWM Dither output ENABLED")
                                                  : F("PWM output not enabled; check shutdown state."));
    }
    else if (subCmd == "off")
    {
      dma_sqw::enableOutput(false);
      DebugPort.println(F("PWM Dither output DISABLED (MUTED)"));
    }
    else
    {
      DebugPort.println(F("ERR: Unknown sqw subcommand. Use: status, freq <Hz>, on, off"));
    }
  }
  else if (name == "ddsfreq")
  {
    if (arg.length() == 0)
    {
      DebugPort.printf("DDS Center Frequency: %.2f Hz\n", dpll::getDdsCenterFreq());
    }
    else
    {
      float f = arg.toFloat();
      dpll::setDdsCenterFreq(f);
      DebugPort.printf("DDS Center Frequency set to: %.2f Hz\n", dpll::getDdsCenterFreq());
    }
  }
  else if (name == "ddsrange")
  {
    if (arg.length() == 0)
    {
      DebugPort.printf("DDS Frequency Limits: %.1f - %.1f Hz\n", dpll::getDdsMinFreq(), dpll::getDdsMaxFreq());
    }
    else
    {
      int sp2 = arg.indexOf(' ');
      if (sp2 > 0)
      {
        float minF = arg.substring(0, sp2).toFloat();
        float maxF = arg.substring(sp2 + 1).toFloat();
        dpll::setDdsFreqLimits(minF, maxF);
        DebugPort.printf("DDS Frequency Limits set to: %.1f - %.1f Hz\n", dpll::getDdsMinFreq(), dpll::getDdsMaxFreq());
      }
      else
      {
        DebugPort.println(F("ERR: Usage: ddsrange <min_hz> <max_hz>"));
      }
    }
  }
  else if (name == "edge")
  {
    if (arg.length() == 0)
    {
      const char* edgeNames[] = {"RISING", "FALLING"};
      DebugPort.printf("Capture edges: REF (PA0) = %s (%u), ZCD (PA1) = %s (%u)\n",
                       edgeNames[(uint8_t)phase_capture::getRefEdge()], (uint8_t)phase_capture::getRefEdge(),
                       edgeNames[(uint8_t)phase_capture::getZcdEdge()], (uint8_t)phase_capture::getZcdEdge());
    }
    else
    {
      int sp2 = arg.indexOf(' ');
      int p1 = (sp2 < 0) ? arg.toInt() : arg.substring(0, sp2).toInt();
      int p2 = (sp2 < 0) ? p1 : arg.substring(sp2 + 1).toInt();
      if (p1 >= 0 && p1 <= 1 && p2 >= 0 && p2 <= 1)
      {
        if (p1 != phase_capture::getRefEdge() || p2 != phase_capture::getZcdEdge()) {
          dpll::invalidateTrackingMemory();
        }
        phase_capture::setRefEdge((phase_capture::EdgePolarity)p1);
        phase_capture::setZcdEdge((phase_capture::EdgePolarity)p2);
        const char* edgeNames[] = {"RISING", "FALLING"};
        DebugPort.printf("Capture edges set: REF=%s, ZCD=%s\n", edgeNames[p1], edgeNames[p2]);
      }
      else
      {
        DebugPort.println(F("ERR: edge <ref 0..1> [zcd 0..1] (0=Rising, 1=Falling)"));
      }
    }
  }
  else if (name == "dir" || name == "direction")
  {
    if (arg.length() == 0)
    {
      DebugPort.printf("Tracking Direction: %s (%u)\n",
                       dpll::getTrackingDirection() == dpll::TRACKING_DIR_INVERTED ? "INVERTED (Parallel fp)" : "NORMAL (Series fs)",
                       (uint8_t)dpll::getTrackingDirection());
    }
    else if (arg == "0" || arg == "normal" || arg == "fs")
    {
      dpll::setTrackingDirection(dpll::TRACKING_DIR_NORMAL);
      DebugPort.println(F("Tracking Direction set to NORMAL (Series fs resonance)."));
    }
    else if (arg == "1" || arg == "inverted" || arg == "fp" || arg == "inv")
    {
      dpll::setTrackingDirection(dpll::TRACKING_DIR_INVERTED);
      DebugPort.println(F("Tracking Direction set to INVERTED (Parallel fp resonance / Inverting)."));
    }
    else
    {
      DebugPort.println(F("ERR: Usage: dir <0=normal|1=inverted>"));
    }
  }
  else if (name == "phasesrc" || name == "phasesource")
  {
    if (arg.length() == 0)
    {
      DebugPort.printf("Phase Measurement Source: %s (%u)\n",
                       s_phaseSource == PHASE_SOURCE_GOERTZEL ? "Goertzel Dual ADC (PC4/PA7)" : "ZCD Input Capture (PA0/PA1)",
                       (uint8_t)s_phaseSource);
    }
    else if (arg == "0" || arg == "zcd")
    {
      setPhaseSource(PHASE_SOURCE_ZCD);
      DebugPort.println(F("Phase Measurement Source set to ZCD Input Capture (PA0/PA1)."));
    }
    else if (arg == "1" || arg == "goertzel" || arg == "adc")
    {
      setPhaseSource(PHASE_SOURCE_GOERTZEL);
      DebugPort.println(F("Phase Measurement Source set to Goertzel Dual ADC (PC4/PA7)."));
    }
    else
    {
      DebugPort.println(F("ERR: Usage: phasesrc <0=zcd|1=goertzel>"));
    }
  }
  else if (name == "snap" || name == "wave")
  {
    uint16_t curBuf[240];
    uint16_t refBuf[240];
    uint16_t count = 0;
    float fDrive = 0.0f;
    float atten = 0.3333f;
    if (goertzel_capture::captureSnapshot(curBuf, refBuf, 240, count, fDrive, atten))
    {
      DebugPort.printf("--- ADC Waveform Snapshot (%u samples @ 750 kSPS, f_drive: %.1f Hz) ---\n", count, fDrive);
      uint16_t minV = 4095, maxV = 0;
      uint32_t sumV = 0;
      for (uint16_t i = 0; i < count; i++) {
        if (curBuf[i] < minV) minV = curBuf[i];
        if (curBuf[i] > maxV) maxV = curBuf[i];
        sumV += curBuf[i];
      }
      float avgCounts = (float)sumV / (float)count;
      float vMin = minV * (3.3f / 4095.0f);
      float vMax = maxV * (3.3f / 4095.0f);
      float vMid = avgCounts * (3.3f / 4095.0f);
      float vPk = (vMax - vMin) * 0.5f;
      float vBurdenPk = vPk / atten;
      DebugPort.printf("PC4 (CT Current): Min: %.2fV (%u), Max: %.2fV (%u), Mid/Offset: %.2fV, Peak: %.2fV (Burden: %.2fV pk)\n",
                       vMin, minV, vMax, maxV, vMid, vPk, vBurdenPk);
      DebugPort.println(F("First 24 samples (counts):"));
      for (uint16_t i = 0; i < 24 && i < count; i++) {
        DebugPort.printf("%u ", curBuf[i]);
      }
      DebugPort.println();
    }
    else
    {
      DebugPort.println(F("ERR: Goertzel capture hardware not running or no data."));
    }
  }
  else
  {
    DebugPort.println("ERR: Unknown command. Type \"help\".");
  }
}

// UART command parser (non-blocking: one char per call).
void processSerialDebugCommand()
{
  static String cmd = "";

  if (!DebugPort.available())
  {
    return; // Nothing to read, return immediately
  }

  char c = (char)DebugPort.read();
  if (c == '\n')
  {
    cmd.trim();
    if (cmd.length() > 0)
    {
      handleDebugCommand(cmd);
    }
    cmd = "";
  }
  else if (c != '\r')
  {
    cmd += c;
  }
}

void heartbeat()
{
  static uint32_t lastToggleTime = 0;
  uint32_t currentTime = millis();

  if (currentTime - lastToggleTime >= 500)
  {
    lastToggleTime = currentTime;
    digitalToggleFast(HEARTBEAT_LED_PN);
  }
}

// ===========================================================================
// Firmware-Driven Phase Response (Bode Plot) Sweep State Machine
// ===========================================================================
namespace {
enum BodeSweepPhase : uint8_t {
  BODE_IDLE = 0,
  BODE_PRE_FREQ_SETTLE,  // Wait 5 ms after setting frequency before turning on PA5
  BODE_PULSE_RINGUP,     // Wait acoustic ring-up settle time inside the PA5 pulse
  BODE_PULSE_CAPTURE,    // Collect steady-state ZCD phase samples while PA5 is still HIGH
  BODE_REST_GAP          // Wait restGapMs with PA5 LOW before next frequency step
};

BodeSweepPhase s_bodePhase       = BODE_IDLE;
float          s_bodeStartFreq   = 20000.0f;
float          s_bodeStopFreq    = 40000.0f;
float          s_bodeStepFreq    = 100.0f;
float          s_bodeCurrentFreq = 20000.0f;
uint32_t       s_bodePulseOnMs   = 60U;
uint32_t       s_bodeRestGapMs   = 150U;
uint16_t       s_bodeStepIndex   = 0U;
uint16_t       s_bodeTotalSteps  = 0U;
uint32_t       s_bodePhaseMs     = 0U;
AdaptiveRefinement s_adaptiveSearch;
bool s_adaptiveSweep = false;
uint8_t s_adaptiveMode = 0;
} // namespace

bool isBodeSweepActive()
{
  return s_bodePhase != BODE_IDLE;
}

void startBodeSweep(float startFreq, float stopFreq, float stepFreq, uint32_t pulseOnMs, uint32_t restGapMs)
{
  if (output_interlock::isShutdown() || isBodeSweepActive()) return;
  if (!dma_sqw::isSupportedFrequency(startFreq) || !dma_sqw::isSupportedFrequency(stopFreq) ||
      !isfinite(stepFreq) || stopFreq < startFreq || stepFreq < 0.5f)
  {
    DebugPort.println(F("[BODE] Invalid sweep parameters"));
    return;
  }

  if (pulseOnMs < 15U) pulseOnMs = 15U;
  if (pulseOnMs > 10000U) pulseOnMs = 10000U;
  if (restGapMs < 10U) restGapMs = 10U;
  if (restGapMs > 30000U) restGapMs = 30000U;

  uint32_t steps = (uint32_t)floorf((stopFreq - startFreq) / stepFreq + 1.0001f);
  if (steps < 1U) steps = 1U;
  if (steps > 5000U) steps = 5000U;

  sonication::stop();
  s_adaptiveSweep = false;

  s_bodeStartFreq   = startFreq;
  s_bodeStopFreq    = stopFreq;
  s_bodeStepFreq    = stepFreq;
  s_bodePulseOnMs   = pulseOnMs;
  s_bodeRestGapMs   = restGapMs;
  s_bodeStepIndex   = 1U;
  s_bodeTotalSteps  = (uint16_t)steps;
  s_bodeCurrentFreq = startFreq;

  // Disengage closed-loop PID and set first frequency
  dpll::setManualMode(true);
  dpll::manualSetFreq(s_bodeCurrentFreq);

  s_bodePhase   = BODE_PRE_FREQ_SETTLE;
  s_bodePhaseMs = millis();

  DebugPort.printf("[BODE] Started: %.1f -> %.1f Hz (step=%.1f Hz, %u steps, pulse=%u ms, gap=%u ms)\n",
                   startFreq, stopFreq, stepFreq, (unsigned)steps, (unsigned)pulseOnMs, (unsigned)restGapMs);
}

void startAdaptiveSweep(float low, float high, float resolution, uint32_t pulse, uint32_t gap, uint8_t mode, uint16_t budget, uint8_t stagePoints)
{
  if (output_interlock::isShutdown() || isBodeSweepActive() ||
      s_phaseSource != PHASE_SOURCE_GOERTZEL || pulse < 15 || pulse > 10000 ||
      gap < 10 || gap > 30000 ||
      !s_adaptiveSearch.begin(low, high, resolution, mode, budget, stagePoints)) return;
  startBodeSweep(low, high, fmaxf(0.5f, (high - low) / (budget - 1)), pulse, gap);
  if (!isBodeSweepActive()) return;
  s_adaptiveSweep = true;
  s_adaptiveMode = mode;
  s_bodeTotalSteps = budget;
  s_bodeCurrentFreq = s_adaptiveSearch.nextFrequency();
  dpll::manualSetFreq(s_bodeCurrentFreq);
}

void stopBodeSweep()
{
  if (s_bodePhase == BODE_IDLE) return;

  sonication::stop();

  BodeSweepPointPacket pkt{};
  pkt.state          = 2U; // ABORTED
  if (s_adaptiveSweep) {
    pkt.adaptiveBracketHz = s_adaptiveSearch.bracketWidth(); pkt.adaptiveStatus = s_adaptiveSearch.status();
    pkt.refinementStage = s_adaptiveSearch.stage(); pkt.pointRole = s_adaptiveSearch.role();
  }
  pkt.valid          = 0U;
  pkt.stepIndex      = s_bodeStepIndex;
  pkt.totalSteps     = s_bodeTotalSteps;
  pkt.sampleCount    = 0U;
  pkt.targetFreqHz   = s_bodeCurrentFreq;
  pkt.measuredFreqHz = s_bodeCurrentFreq;
  pkt.phaseDiffNs    = 0.0f;
  pkt.phaseDegrees   = 0.0f;
  com::sendPacket(OPCODE_BODE_SWEEP_POINT, 0, (const uint8_t *)&pkt, sizeof(pkt));

  s_bodePhase = BODE_IDLE;
  s_adaptiveSweep = false;

  // A normal abort may resume tracking, but a shutdown must keep PA8 muted.
  if (!output_interlock::isShutdown()) {
    dpll::reset();
    dpll::enable(true);
  }
  DebugPort.println(F("[BODE] Aborted"));
}

void processBodeSweep()
{
  if (s_bodePhase == BODE_IDLE) return;
  if (output_interlock::isShutdown()) {
    stopBodeSweep();
    return;
  }

  const uint32_t nowMs     = millis();
  const uint32_t elapsedMs = nowMs - s_bodePhaseMs;

  // Reserve 2 ms before the end of pulseOnMs so measurement completes while PA5 is still HIGH.
  // Also cap the active capture window to at most 35 ms (~1150 cycles at 33 kHz) at the tail of the pulse
  // so kMaxWindowSamples (1536 samples) never overflows on long pulses (e.g. 250 ms) and always measures
  // fully-developed steady-state cavitation.
  const uint32_t effectivePulseMs = (s_bodePulseOnMs > 4U) ? (s_bodePulseOnMs - 2U) : s_bodePulseOnMs;
  uint32_t ringupMs = (effectivePulseMs * 40U) / 100U;
  if (effectivePulseMs > 45U && (effectivePulseMs - ringupMs) > 35U) {
    ringupMs = effectivePulseMs - 35U;
  }
  if (ringupMs < 6U) ringupMs = 6U;
  if (effectivePulseMs > 10U && ringupMs > (effectivePulseMs - 8U)) {
    ringupMs = effectivePulseMs - 8U;
  }

  switch (s_bodePhase)
  {
    case BODE_PRE_FREQ_SETTLE:
      if (elapsedMs >= 5U) {
        // Trigger 1 short sonication pulse on PA5
        if (!sonication::start(s_bodePulseOnMs, 0U, 1U)) {
          stopBodeSweep();
          return;
        }
        s_bodePhaseMs = nowMs;
        s_bodePhase   = BODE_PULSE_RINGUP;
      }
      break;

    case BODE_PULSE_RINGUP:
      if (elapsedMs >= ringupMs) {
        // Acoustic ring-up complete; clear capture window to collect clean steady-state ZCD edges
        phase_capture::resetFilterState();
        phase_capture::clearWindowData();
        s_bodePhase = BODE_PULSE_CAPTURE;
      }
      break;

    case BODE_PULSE_CAPTURE:
      if (elapsedMs >= effectivePulseMs) {
        // Consume phase window while PA5 is still HIGH (before dying-pulse ringdown)
        phase_capture::CaptureData cap = phase_capture::getData();
        phase_capture::PhaseWindowData win{};
        if (s_phaseSource == PHASE_SOURCE_ZCD) win = phase_capture::consumeWindowData();
        phase_capture::clearWindowData();

        // Turn off PA5 immediately now that measurement is complete
        sonication::stop();

        // Check Goertzel capture metrics for this frequency point
        goertzel_capture::GoertzelMetrics gM = goertzel_capture::getMetrics();

        float measuredFreq = (cap.refValid && cap.frequencyHz > 1.0f) ? cap.frequencyHz : s_bodeCurrentFreq;
        float phaseNs      = 0.0f;
        float phaseDeg     = 0.0f;
        uint16_t samples   = 0U;
        uint8_t isValid    = 0U;

        if (s_phaseSource == PHASE_SOURCE_GOERTZEL) {
          if (gM.valid) {
            phaseNs  = gM.phaseDiffNs;
            phaseDeg = gM.phaseDiffDeg;
            samples  = goertzel_capture::N_SAMPLES;
            isValid  = 1U;
          }
        } else {
          if (win.phaseComputed && win.sampleCount >= 2U) {
            phaseNs  = win.phaseDiffNs;
            phaseDeg = win.phaseDegrees;
            samples  = (win.acceptedCount > 0U) ? win.acceptedCount : win.sampleCount;
            isValid  = 1U;
          } else if (cap.valid) {
            phaseNs  = cap.phaseDiffNs;
            phaseDeg = (measuredFreq > 1.0f) ? (cap.phaseDiffNs * measuredFreq * 360.0e-9f) : 0.0f;
            while (phaseDeg > 180.0f)  phaseDeg -= 360.0f;
            while (phaseDeg < -180.0f) phaseDeg += 360.0f;
            samples  = 1U;
            isValid  = 1U;
          }
        }

        s_latestCaptureData = cap;
        if (isValid) {
          s_latestFilteredPhaseNs = phaseNs;
          s_haveFilteredPhase     = true;
          s_holdPhaseNs           = phaseNs;
        } else {
          s_haveFilteredPhase     = false;
        }

        bool isLastStep = (s_bodeStepIndex >= s_bodeTotalSteps);
        const uint16_t measuredStage = s_adaptiveSweep ? s_adaptiveSearch.stage() : 0;
        const uint8_t measuredRole = s_adaptiveSweep ? s_adaptiveSearch.role() : 0;
        if (s_adaptiveSweep) {
          const float value = s_adaptiveSearch.invalid() ? NAN :
              (s_adaptiveMode == 1 ? phaseDeg : gM.currentAmpA);
          const bool more = s_adaptiveSearch.observe(value, isValid != 0 && gM.valid, phaseDeg);
          if (s_adaptiveSearch.invalid()) { stopBodeSweep(); break; }
          isLastStep = !more;
        }

        BodeSweepPointPacket pkt{};
        pkt.state          = isLastStep ? 0U : 1U; // 0=COMPLETED, 1=RUNNING
        pkt.valid          = isValid;
        pkt.stepIndex      = s_bodeStepIndex;
        pkt.totalSteps     = s_bodeTotalSteps;
        pkt.sampleCount    = samples;
        pkt.targetFreqHz        = s_bodeCurrentFreq;
        pkt.measuredFreqHz      = measuredFreq;
        pkt.phaseDiffNs         = phaseNs;
        pkt.phaseDegrees        = phaseDeg;
        pkt.currentMagnitude_mA = gM.currentAmpA * 1000.0f; // Transducer peak current magnitude (mA)
        if (s_adaptiveSweep) {
          pkt.adaptiveBracketHz = s_adaptiveSearch.bracketWidth();
          pkt.adaptiveStatus = isLastStep ? s_adaptiveSearch.status() : 1;
          pkt.refinementStage = measuredStage; pkt.pointRole = measuredRole;
          pkt.referenceCurrentChangePct = s_adaptiveSearch.referenceCurrentChangePct();
          pkt.referencePhaseChangeDeg = s_adaptiveSearch.referencePhaseChangeDeg();
          pkt.variationCurrent_mA = s_adaptiveSearch.variationAmp() * 1000;
          pkt.adaptiveCandidateHz = s_adaptiveSearch.candidateFrequency();
        }
        com::sendPacket(OPCODE_BODE_SWEEP_POINT, 0, (const uint8_t *)&pkt, sizeof(pkt));

        DebugPort.printf("[BODE %u/%u] Target=%.1f Hz | Meas=%.2f Hz | Phase=%.2f deg (%.1f ns) | I=%.1f mA | N=%u %s\n",
                         (unsigned)s_bodeStepIndex, (unsigned)s_bodeTotalSteps,
                         s_bodeCurrentFreq, measuredFreq, phaseDeg, phaseNs,
                         gM.currentAmpA * 1000.0f,
                         (unsigned)samples, isValid ? "OK" : "NO_SIGNAL");

        if (isLastStep) {
          s_bodePhase = BODE_IDLE;
          // Restore closed-loop DPLL operation
          dpll::setManualMode(false);
          dpll::reset();
          dpll::enable(true);
          DebugPort.println(F("[BODE] Sweep completed -> Restored closed-loop DPLL"));
        } else {
          s_bodePhaseMs = millis();
          s_bodePhase   = BODE_REST_GAP;
        }
      }
      break;

    case BODE_REST_GAP:
      if (elapsedMs >= s_bodeRestGapMs) {
        s_bodeStepIndex++;
        float nextFreq = s_bodeStartFreq + (float)(s_bodeStepIndex - 1U) * s_bodeStepFreq;
        if (s_adaptiveSweep) nextFreq = s_adaptiveSearch.nextFrequency();
        else if (nextFreq > s_bodeStopFreq || s_bodeStepIndex == s_bodeTotalSteps) {
          nextFreq = s_bodeStopFreq;
        }
        s_bodeCurrentFreq = nextFreq;
        dpll::manualSetFreq(s_bodeCurrentFreq);
        s_bodePhaseMs = millis();
        s_bodePhase   = BODE_PRE_FREQ_SETTLE;
      }
      break;

    default:
      s_bodePhase = BODE_IDLE;
      break;
  }
}
