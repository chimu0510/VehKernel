# SPDX-License-Identifier: GPL-3.0-or-later
# The remote control's input (spec 0010, spec 0019), from the MCU's
# manual_control_input, on /vehkernel/manual_control_input.

# The MCU's time of publication, on the companion computer's clock.
std_msgs/Header header

uint8 SOURCE_USB_GAMEPAD=0
uint8 SOURCE_SIMULATED=1
uint8 source

bool connected
float32[4] sticks          # left x, left y, right x, right y; -1 to 1, x right, y forward
float32[2] triggers        # left, right; 0 to 1
uint16 buttons             # bit n: gamepad_button n pressed
