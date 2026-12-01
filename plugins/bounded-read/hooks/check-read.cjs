'use strict';

const fs = require('node:fs');

const event = JSON.parse(fs.readFileSync(0, 'utf8'));
if (event.tool_name !== 'read_file') process.exit(0);

const input = event.tool_input;
const args = input && typeof input === 'object' ? input : {};
const end = args.EndLine ?? args.endLine ?? args.end_line;
const limit = args.limit ?? args.Limit;
const bounded = (Number.isInteger(end) && end > 0)
  || (Number.isInteger(limit) && limit > 0);

if (!bounded) {
  process.stdout.write(JSON.stringify({
    hookSpecificOutput: {
      hookEventName: 'PreToolUse',
      permissionDecision: 'deny',
      permissionDecisionReason: 'read_file requires EndLine or a positive limit. Use a bounded range.'
    }
  }));
}
