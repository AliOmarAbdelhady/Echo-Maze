# Security policy

## Reporting a vulnerability

Please **do not open a public issue** for security problems. Report them privately through
[GitHub Security Advisories](https://github.com/AliOmarAbdelhady/Echo-Maze/security/advisories/new).
You will get an acknowledgement within a few days.

## Scope and known design limits

EchoMaze is a hobby/research robot meant for a trusted local network:

- The gateway (`echomaze_ui_bridge`, port 8080) has **no authentication** and allows cross-origin requests so the
  web and mobile apps can reach it. Run it only on networks you trust; anyone on the network can drive the robot.
- The robot ⇄ laptop link (TCP 5000) is unauthenticated and unencrypted.
- When the car cannot join a known Wi-Fi network it opens an access point with a **default password**
  (`echomaze123`, see `firmware_esp32/src/main.cpp`). Change it before using the car anywhere shared.
- Wi-Fi credentials live in `firmware_esp32/include/secrets.h`, which is git-ignored. Never commit it.
- Optional assistant LLM keys are read from the environment or `~/.config/echomaze/assistant.env`, never from the
  repository.
- `apps/mobile/android/app/debug.keystore` is the standard public React Native **debug** key, not a secret.

Reports about these documented limits are still welcome if you see a practical improvement.
