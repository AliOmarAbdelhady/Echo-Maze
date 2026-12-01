int16 cell_x
int16 cell_y
# Raw firmware ARM-relative cardinal index: 0 at ARM, increments CCW/left.
# echomaze_brain maps this through configured start_heading into maze N/E/S/W.
uint8 heading
uint8 walls
uint8 confidence_left
uint8 confidence_front
uint8 confidence_right
