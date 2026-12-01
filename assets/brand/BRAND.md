# EchoMaze Brand Guidelines & Identity System

## 1. Concept & Identity
The **EchoMaze** brand mark visualizes an autonomous robot mapping and navigating an unknown physical labyrinth using acoustic sonar sensing.
- **The Maze / Grid Structure (Left)**: Orthogonal corridors and barrier walls representing physical maze obstacles, geometric structure, and autonomous path planning.
- **The Sonar Echo Arcs (Right)**: Concentric acoustic wave arcs propagating outward into unexplored territory, embodying high-frequency echolocation and range sensing.
- **The Core Beacon (Center)**: An active emitter node at `(216, 256)` representing the autonomous rover itself, processing echoes and determining real-time trajectories.
- **Scale Invariance**: The mark has zero internal typography, bold high-contrast strokes (24–32 px base stroke weight on a 512×512 grid), allowing it to render legibly at both 16×16 px (browser favicon) and 1024×1024 px (app store / splash screen).

---

## 2. Colour Palette & Design Tokens
All brand colors are directly linked to the EchoMaze design system tokens (`apps/web/src/theme.css` and `apps/mobile/src/theme.ts`):

| Token | Hex / Value | Role / Usage |
|---|---|---|
| **Primary** | `#0ea5e9` (Sky 500) | Primary brand color, active sonar arcs, brand highlights |
| **Primary Hover / Deep** | `#0284c7` (Sky 600) | Gradient depth, active states, outer boundary strokes |
| **Primary Highlight** | `#38bdf8` (Sky 400) | Front wavefront highlight, sensor emitter node, glow |
| **Dark Base (Background)** | `#090d16` | App background, splash background, adaptive icon canvas |
| **Surface Dark** | `#111827` (Gray 900) | Card headers, elevated panels |
| **Text Main (Light)** | `#f8fafc` (Slate 50) | Monochrome mark on dark backgrounds, primary title |
| **Text Muted** | `#94a3b8` (Slate 400) | Subtitles, status telemetry |
| **Text Light-Mode** | `#0f172a` (Slate 900) | Wordmark on light theme |
| **Success / Nav Path** | `#10b981` (Emerald 500) | Robot solved path, telemetry online pill |

---

## 3. Brand Assets & Variants

| File | Purpose | Notes |
|---|---|---|
| `logo.svg` | Primary full-colour vector mark | Features the sky-blue gradient (`#38bdf8` → `#0ea5e9` → `#0284c7`) |
| `logo-mono.svg` | High-contrast monochrome vector | Crisp white `#f8fafc` on transparent background |
| `logo-dark.svg` | Dark-mode optimized vector mark | Vibrant contrast on `#090d16` surfaces |
| `logo-light.svg` | Light-mode optimized vector mark | Deep sky/slate tones on bright surfaces |
| `logo-wordmark.svg` | Combined mark + "EchoMaze" typography | Horizontal lockup for cockpit headers and desktop navigation |

---

## 4. Clear Space & Safe Zones
- **Clear Space**: Maintain a minimum exclusion zone of at least $0.25 \times \text{height}$ around the mark. No text, buttons, or border lines may intrude into this clearance zone.
- **Android Adaptive Icon Safe Zone**:
  - Android adaptive icons occupy a 108×108 dp canvas (1024×1024 px source).
  - The critical safe zone is the central **66.6%** circle (diameter = 682 px).
  - All visual elements of the logo mark must sit inside this central safe circle to ensure no cropping on circular, squircle, or teardrop launcher masks.
- **Minimum Sizing**:
  - Standalone Mark: 16×16 px minimum.
  - Wordmark Lockup: 120 px width minimum (text must remain legible).

---

## 5. Usage Rules (Do's and Don'ts)

### Do:
- **DO** use `logo.svg` on dark backgrounds (`#090d16`, `#111827`, `#151d2e`).
- **DO** use `logo-mono.svg` for single-color printing, notification icons, or embedded monochrome badges.
- **DO** maintain the exact proportions (1:1 aspect ratio for the mark).
- **DO** preserve the contrast between the maze grid and sonar arcs.

### Don't:
- **DON'T** put text, slogans, or labels inside the logo mark.
- **DON'T** rotate, skew, or distort the mark.
- **DON'T** swap the colors with unapproved palettes (e.g. magenta or orange).
- **DON'T** place the full-colour mark on low-contrast backgrounds without a container.
- **DON'T** add drop shadows or artificial glow effects that compromise edge crispness at small scales.
