#pragma once

// Main-loop software latch. Only an explicit Run/Enable command may clear it.
// Interrupt handlers do not access it; shutdown also stops the sonication timer.
namespace output_interlock {
namespace detail {
inline bool shutdownLatched = false;
}
inline bool isShutdown() { return detail::shutdownLatched; }
inline void latchShutdown() { detail::shutdownLatched = true; }
inline void resume() { detail::shutdownLatched = false; }
}
