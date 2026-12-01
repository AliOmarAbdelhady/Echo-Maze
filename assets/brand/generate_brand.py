import os
import subprocess
from PIL import Image

def get_logo_svg(mode="color"):
    # Clean, balanced, iconic geometric mark:
    # 512x512 canvas.
    # Center origin for sonar arcs: cx = 216, cy = 256.
    # Maze corridors on left (x: 48 to 216).
    # Sonar arcs radiating to right (r = 80, 148, 216).
    
    if mode == "color":
        defs = """  <defs>
    <linearGradient id="emPrimaryGrad" x1="0%" y1="0%" x2="100%" y2="100%">
      <stop offset="0%" stop-color="#38bdf8" />
      <stop offset="50%" stop-color="#0ea5e9" />
      <stop offset="100%" stop-color="#0284c7" />
    </linearGradient>
    <linearGradient id="emPathGrad" x1="0%" y1="100%" x2="100%" y2="0%">
      <stop offset="0%" stop-color="#0284c7" />
      <stop offset="60%" stop-color="#0ea5e9" />
      <stop offset="100%" stop-color="#38bdf8" />
    </linearGradient>
  </defs>"""
        wall_stroke = "url(#emPrimaryGrad)"
        echo_stroke = "url(#emPrimaryGrad)"
        path_stroke = "url(#emPathGrad)"
        beacon_fill = "#38bdf8"
        beacon_center = "#f8fafc"
        pulse_dots = "#38bdf8"
    elif mode == "dark":
        defs = """  <defs>
    <linearGradient id="emDarkGrad" x1="0%" y1="0%" x2="100%" y2="100%">
      <stop offset="0%" stop-color="#38bdf8" />
      <stop offset="100%" stop-color="#0ea5e9" />
    </linearGradient>
  </defs>"""
        wall_stroke = "url(#emDarkGrad)"
        echo_stroke = "url(#emDarkGrad)"
        path_stroke = "#38bdf8"
        beacon_fill = "#38bdf8"
        beacon_center = "#090d16"
        pulse_dots = "#38bdf8"
    elif mode == "light":
        defs = """  <defs>
    <linearGradient id="emLightGrad" x1="0%" y1="0%" x2="100%" y2="100%">
      <stop offset="0%" stop-color="#0284c7" />
      <stop offset="100%" stop-color="#0369a1" />
    </linearGradient>
  </defs>"""
        wall_stroke = "url(#emLightGrad)"
        echo_stroke = "url(#emLightGrad)"
        path_stroke = "#0284c7"
        beacon_fill = "#0284c7"
        beacon_center = "#ffffff"
        pulse_dots = "#0284c7"
    elif mode == "mono":
        defs = ""
        wall_stroke = "#f8fafc"
        echo_stroke = "#f8fafc"
        path_stroke = "#f8fafc"
        beacon_fill = "#f8fafc"
        beacon_center = "#090d16"
        pulse_dots = "#f8fafc"

    return f"""<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 512 512" width="100%" height="100%">
{defs}
  <!-- Maze Boundary & Corridors (Left & Top/Bottom) -->
  <path d="M 216 40 L 80 40 A 32 32 0 0 0 48 72 L 48 440 A 32 32 0 0 0 80 472 L 216 472" 
        fill="none" stroke="{wall_stroke}" stroke-width="32" stroke-linecap="round" stroke-linejoin="round" />

  <!-- Maze Inner Walls -->
  <path d="M 120 116 L 120 396 L 216 396" 
        fill="none" stroke="{wall_stroke}" stroke-width="26" stroke-linecap="round" stroke-linejoin="round" />

  <path d="M 120 188 L 176 188 L 176 256" 
        fill="none" stroke="{wall_stroke}" stroke-width="24" stroke-linecap="round" stroke-linejoin="round" />
  
  <path d="M 120 324 L 176 324" 
        fill="none" stroke="{wall_stroke}" stroke-width="24" stroke-linecap="round" stroke-linejoin="round" />

  <!-- Autonomous Robot Navigation Path -->
  <path d="M 48 256 L 84 256 L 84 116 L 216 116" 
        fill="none" stroke="{path_stroke}" stroke-width="20" stroke-linecap="round" stroke-linejoin="round" />

  <!-- Sonar Echo Wavefront Arcs (Right Emitter Cone) -->
  <path d="M 262 190 A 80 80 0 0 1 262 322" 
        fill="none" stroke="{echo_stroke}" stroke-width="24" stroke-linecap="round" />

  <path d="M 290 128 A 148 148 0 0 1 290 384" 
        fill="none" stroke="{echo_stroke}" stroke-width="28" stroke-linecap="round" />

  <path d="M 307 60 A 216 216 0 0 1 307 452" 
        fill="none" stroke="{echo_stroke}" stroke-width="32" stroke-linecap="round" />

  <!-- Central Autonomous Robot Node (Sonar Emitter) -->
  <circle cx="216" cy="256" r="26" fill="{beacon_fill}" />
  <circle cx="216" cy="256" r="11" fill="{beacon_center}" />

  <!-- Forward Sonar Ping Waveguides -->
  <circle cx="356" cy="256" r="8" fill="{pulse_dots}" />
  <circle cx="436" cy="256" r="10" fill="{pulse_dots}" />
</svg>"""

def get_wordmark_svg(mode="color"):
    mark = get_logo_svg(mode)
    # Extract inner body without outer svg tag
    start = mark.find(">") + 1
    end = mark.rfind("</svg>")
    inner = mark[start:end]
    
    text_color = "#f8fafc" if mode != "light" else "#0f172a"
    accent_color = "#0ea5e9" if mode != "mono" else text_color
    
    return f"""<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 680 160" width="100%" height="100%">
  <!-- Scaled Mark -->
  <g transform="translate(10, 10) scale(0.2734)">
{inner}
  </g>
  <!-- Wordmark Text -->
  <text x="175" y="104" font-family="-apple-system, BlinkMacSystemFont, 'Inter', 'Segoe UI', Roboto, sans-serif" font-weight="800" font-size="64" letter-spacing="-1" fill="{text_color}">Echo<tspan fill="{accent_color}">Maze</tspan></text>
</svg>"""

base_dir = os.path.dirname(os.path.abspath(__file__))
with open(os.path.join(base_dir, "logo.svg"), "w") as f:
    f.write(get_logo_svg("color"))

with open(os.path.join(base_dir, "logo-mono.svg"), "w") as f:
    f.write(get_logo_svg("mono"))

with open(os.path.join(base_dir, "logo-dark.svg"), "w") as f:
    f.write(get_logo_svg("dark"))

with open(os.path.join(base_dir, "logo-light.svg"), "w") as f:
    f.write(get_logo_svg("light"))

with open(os.path.join(base_dir, "logo-wordmark.svg"), "w") as f:
    f.write(get_wordmark_svg("color"))

print("Brand SVGs generated successfully in", base_dir)
