# @rc-car/mobile — EchoMaze phone cockpit

Expo app (**Expo SDK 58**, React Native 0.88, React 19.3) that drives the robot through the gateway
(`ui_bridge` / Rust gateway on `http://<laptop-ip>:8080`, WebSocket on the same port).

```sh
pnpm install                          # from the repo root
pnpm --filter @rc-car/mobile typecheck
pnpm --filter @rc-car/mobile test     # jest-expo, 16 suites / 238 tests
```

## Running on a phone

The phone and the laptop must be on the same Wi-Fi. The gateway must listen on all interfaces with port 8080
reachable from the LAN (see `docs/MAC-SETUP.md`). The gateway runs on the **laptop**, not on the car
(`echomaze.local` is the car's name). When the saved host does not answer, the app finds the laptop on the Wi-Fi by
itself (`src/logic/discovery.ts`, the badge shows SEARCHING...) and saves it. You can still type the laptop's LAN IP
(for example `192.168.1.23`) in the gateway host field; `:8080` is added for you. A DHCP reservation for the laptop in
the router keeps the address fixed.

### Option 1 — Expo Go (fastest, no native build)

The Expo Go app from the stores only runs the **newest** Expo SDK. The SDK 58 build of Expo Go supports only SDK 58
([SDK 58 changelog](https://expo.dev/changelog/sdk-58)). That is why this project moved from SDK 52 to 58: SDK 52
no longer opens in the current store Expo Go.

1. Install Expo Go on the phone ([expo.dev/go](https://expo.dev/go)). It must be the SDK 58 build. If the store has
   not caught up yet, install it from expo.dev/go, or on Android press `a` in the Expo CLI with a device attached.
2. On the laptop, from `apps/mobile`: `pnpm start` (this runs `expo start`). Use `pnpm start --tunnel` only if the phone
   cannot reach the laptop's LAN IP. A tunnel only carries Metro. The phone still talks to the gateway over the LAN.
3. Scan the QR code. On Android, scan it with Expo Go. On iOS, scan it with the Camera app.

Everything the app uses is part of Expo Go: `expo-sensors` (tilt drive), `expo-haptics`, AsyncStorage and
safe-area-context. Expo Go allows cleartext `http://` and `ws://` to LAN IPs. The custom
`plugins/withCleartextNetworkSecurity` plugin only matters for standalone builds (Options 2 and 3).

When Expo releases a newer SDK, the store Expo Go will stop opening this project again. Upgrade with
`npx expo install expo@^<N>.0.0 --fix` and then `npx expo-doctor`, or use Option 2 or 3.

### Option 2 — Debug APK from `android/` (Gradle, no Expo Go)

**`android/` was generated for SDK 52 (it still has `newArchEnabled=false`). It is stale and will not build against SDK 58.**
Before the next APK build, regenerate it on a machine with JDK 17 and the Android SDK:

```sh
cd apps/mobile
npx expo prebuild --clean -p android    # rewrites android/ from app.json + plugins (cleartext network config included)
cd android && ./gradlew assembleDebug    # -> android/app/build/outputs/apk/debug/app-debug.apk
adb install -r app/build/outputs/apk/debug/app-debug.apk
```

After prebuild, check `git diff android/`. Re-apply anything that was hand-edited in `android/` and that is not in
`app.json`, the config plugins or `react-native.config.js`. The New Architecture is mandatory from SDK 55, so the regenerated
project will not have `newArchEnabled=false`. A debug APK still loads JS from Metro (`pnpm start`) unless you build a
release variant (`./gradlew assembleRelease`, which embeds the bundle).

### Option 3 — Development build (EAS or local)

`npx expo install expo-dev-client`, then `eas build -p android --profile development` (or `npx expo run:android`
locally). Use this if you need native modules that are not in Expo Go, or if you want to stay on an SDK after Expo Go moves on.

### Upgrade notes (SDK 52 → 58, 2026-12)

- Android is always edge-to-edge. `StatusBar` no longer takes `backgroundColor`/`translucent`, and `android.statusBar`
  is gone from `app.json`. The dark `SafeAreaView` paints behind the status bar.
- The top-level `splash` key moved to the `expo-splash-screen` config plugin (`app.json` → `plugins`). The new splash
  API centres an icon (`imageWidth: 200`), so the full-screen `assets/splash.png` now shows as a small centred image.
  Swap in a logo-style image if that looks wrong.
- The unused top-level `notification` key was removed (the app does not use `expo-notifications`).
- TypeScript 6: `baseUrl` was removed from `tsconfig.json`, and `types: ["jest"]` was added (TS 6 no longer
  auto-includes `@types/*`).
- Jest 30 + jest-expo 58 + `@react-native/jest-preset` 0.88.1. Tests use @testing-library/react-native 13 with
  react-test-renderer 19.3.
- `npx expo-doctor` reports one remaining expected warning: `android/` exists, so app.json native fields are not
  synced until the prebuild step above is run.

**Still needs a device check:** tilt-drive axis conventions (`src/logic/tiltDrive.ts` was calibrated on
expo-sensors 14; the sensors changelog shows no Android DeviceMotion axis change up to 58.0.5), haptics, the splash
look, status-bar contrast, and the host persisting across restarts.
