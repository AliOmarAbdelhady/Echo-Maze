# @rc-car/assistant-core

Pure deterministic intent parsing and spoken confirmation text. It never executes commands. Spoken goto coordinates are 1-based; returned cells are 0-based. Provide `rows` and `cols` to validate coordinates and resolve corners, and optional `goals` (or `goalCells`) to resolve center to a goal cell.

Build/typecheck with `pnpm --dir packages/assistant-core exec tsc --noEmit`. Tests: `pnpm --dir packages/assistant-core build && pnpm --dir packages/assistant-core exec node --test dist/parseIntent.test.js`.
