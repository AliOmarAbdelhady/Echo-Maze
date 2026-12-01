# @rc-car/wow-core

Pure logic for EchoMaze soundscape mapping, occupancy-grid wall geometry, and telemetry anomaly detection. No DOM, Web Audio, or Three.js dependencies.

`rangeToVoice` clamps valid echo distances to 40–1500 mm and maps proximity linearly: 1500 mm → 200 Hz / 1200 ms; 40 mm → 1200 Hz / 100 ms. Gain rises linearly from 0.2 to 0.6; stereo pan is fixed per sensor. `mixVoices` proportionally scales gains when their sum exceeds 0.6.

`buildWallSegments` accepts the shared OccupancyGrid encoding (`-1` unknown, `0` free, `100` occupied), sampling edges the same way as the web map. Pose rows increase toward negative z, matching the web canvas coordinate frame.

Build and typecheck: `pnpm --dir packages/wow-core exec tsc --noEmit`. Tests: `pnpm --dir packages/wow-core build && pnpm --dir packages/wow-core exec node --test dist/*.test.js`.
