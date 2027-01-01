# region Imports
import math

if __name__ == "__main__":
    from vex import *
# endregion


# region Utility functions
def do_nothing_callback() -> None:
    """A callback that does nothing."""


def in_to_cm(inches: float) -> float:
    """Converts a value in inches to centimeters.

    Args:
        inches: The value in inches to convert to centimeters.

    Returns:
        The converted value in centimeters.
    """
    return inches * 2.54


def degrees_to_radians(angle: float) -> float:
    """Convert degrees to radians.

    Args:
        angle: The angle in degrees.

    Returns:
        The result in radians.
    """
    return angle * (math.pi / 180)


def radians_to_degrees(value: float) -> float:
    """Convert radians to degrees

    Args:
        value: The angle in radians.

    Returns:
        The same angle in degrees.
    """
    return value * 180 / math.pi


# endregion

# region Event listener and autonomous data
on_button_presses = {
    "button_a": do_nothing_callback,
    "button_b": do_nothing_callback,
    "button_up": do_nothing_callback,
    "button_down": do_nothing_callback,
    "button_right": do_nothing_callback,
    "button_left": do_nothing_callback,
}
"""What function should be run on button presses."""

on_screen_press = {"screen": do_nothing_callback}
"""What function should be run on screen presses."""

autonomous_route = {"scoring_direction": None}
# endregion


# region Manage event listeners
def run_button_functions(button_pressed: str) -> None:
    """Runs the correct functions based on on_button_presses dictionary.

    Args:
        button_pressed: The button pressed.  This value should be a, b, up, or
            down.

    Raises:
        ValueError: If button_pressed is not a, b, up, or down.
    """
    # Create temporary dictionary
    temp_dictionary = on_button_presses.copy()

    if button_pressed == "a":
        temp_dictionary["button_a"]()
    elif button_pressed == "b":
        temp_dictionary["button_b"]()
    elif button_pressed == "up":
        temp_dictionary["button_up"]()
    elif button_pressed == "down":
        temp_dictionary["button_down"]()
    elif button_pressed == "right":
        temp_dictionary["button_right"]()
    elif button_pressed == "left":
        temp_dictionary["button_left"]()
    else:
        raise ValueError("Invalid button pressed.")


def run_screen_functions() -> None:
    """A callback to pass into the brain screen pressed callback that just runs
    whatever is in the dictionary."""
    on_screen_press["screen"]()


def create_event_listeners() -> None:
    """Creates event listeners for buttons.

    Connects buttons A, B, Up, Down, Right, and Left to event listeners using
    the run_button_functions function.
    """
    controller.buttonA.pressed(run_button_functions, ("a",))
    controller.buttonB.pressed(run_button_functions, ("b",))
    controller.buttonUp.pressed(run_button_functions, ("up",))
    controller.buttonDown.pressed(run_button_functions, ("down",))
    controller.buttonRight.pressed(run_button_functions, ("right",))
    controller.buttonLeft.pressed(run_button_functions, ("left",))
    brain.screen.pressed(run_screen_functions)


def disable_event_listeners() -> None:
    """Disables button event listeners.

    Disables event listeners for buttonA, buttonB, buttonUp, buttonDown,
    buttonRight, and buttonLeft.
    """
    on_button_presses["button_a"] = do_nothing_callback
    on_button_presses["button_b"] = do_nothing_callback
    on_button_presses["button_up"] = do_nothing_callback
    on_button_presses["button_down"] = do_nothing_callback
    on_button_presses["button_right"] = do_nothing_callback
    on_button_presses["button_left"] = do_nothing_callback
    on_screen_press["screen"] = do_nothing_callback


# endregion


# region Constants
# Robot property constants
DRIVE_WHEELS_DIAMETER: float = in_to_cm(2.75)
"""Diameter in CM."""
ROBOT_WIDTH: float = in_to_cm(14.75)
"""Width of robot in CM"""
GEAR_RATIO: float = 60 / 36
"""Input gear divided by output gear."""

# Turning constants
TURNING_MULTIPLIER: float = 1.05
"""The number to multiply by the theoretical rotations to get actual rotations"""

# Rotating arm constants
ROTATING_ARM_LENGTH: float = in_to_cm(11.5)
"""The length of the rotating arm in CM."""
ROTATION_SENSOR_OFFSET: float = 400
"""The number to be added to whatever the rotation sensor reads to account for
misalignment between rotation sensor range and expected range."""
ROTATION_SENSOR_MULTIPLIER = -1
"""The number to be multiplied by the rotation sensor value."""
ROTATION_SENSOR_MAX_ADD_TURN_ANGLE = 90
"""The maximum angle to add a turn to during calculation."""
UPPER_ARM_EXTRA_ANGLE_OFFSET = -5
"""An extra offset to be added to the upper arms of the DR4B to account for the
lower and upper arm angle not being perfectly equal."""
ARM_PIVOT_HEIGHT: float = in_to_cm(14)
"""The height of the pivot point for the arm in CM."""
ARM_CENTER_LINK_HEIGHT: float = in_to_cm(3.5)
SLOW_SPEED: float = 20
"""The speed to move the arm when close to the desired height, as a percent."""
SLOW_SPEED_TOLERANCE: float = 5
"""The distance from the target to start moving at the slow speed, in CM."""
CLOSE_ENOUGH_TOLERANCE: float = 2
"""The distance where the arm is considered close enough to the target and
stops moving, in CM"""
ARM_MIN_HEIGHT: float = 20
"""The minimum height of the arm, in CM."""
ARM_MAX_HEIGHT: float = 95
"""The maximum height of the arm, in CM."""
ARM_SPEED: float = 50
"""The speed to move the arm at during driver control."""

# X input curve constants
DRIVE_MIN_DEADZONE = 5
DRIVE_NEUTRAL_DEADZONE = 5
DRIVE_MAX_DEADZONE = 5
DRIVE_POSITIVE_BASE = 15
DRIVE_NEGATIVE_BASE = 15
DRIVE_SPEED_MULTIPLIER = 1

# Y input curve constants
STEER_MIN_DEADZONE = 1
STEER_NEUTRAL_DEADZONE = 5
STEER_MAX_DEADZONE = 1
STEER_POSITIVE_BASE = 80
STEER_NEGATIVE_BASE = 80
STEER_SPEED_MULTIPLIER = 0.45

# Toggle motor PID constants
TOGGLE_KP = 0.075
TOGGLE_KI = 0.0035
TOGGLE_KD = 0.0015
TOGGLE_START_I = 0
TOGGLE_SIGN_FLIP = True
TOGGLE_MAX_ACCELERATION = 0
TOGGLE_PID_CONTROLLER: PIDController
"""Define this PID controller in the PID section."""

HEADING_KP = 0.07
HEADING_KI = 0
HEADING_KD = 0
HEADING_START_I = 0
HEADING_SIGN_FLIP = False
HEADING_MAX_ACCELERATION = 0
HEADING_MIN_OUTPUT = -6
HEADING_MAX_OUTPUT = 6
HEADING_PID_CONTROLLER: PIDController
# endregion


# region Math functions
def check_in_range(
    input_value: float,
    min_value: float | None = None,
    max_value: float | None = None,
    min_inclusive: bool = False,
    max_inclusive: bool = False,
) -> None:
    """Check if an input is within a specified range.  Returns nothing if it
    is, and raises a ValueError if it is outside the range.

    Args:
        input_value: The value for the input.
        min_value: The minimum value for the range.
        max_value: The maximum value for the range.
        min_inclusive: Whether the minimum value should be included in the
            range.
        max_inclusive: Whether the maximum value should be included in the
            range.

    Raises:
        ValueError: If input_value is outside the defined range.
    """
    # Check if outside greater than restrictions
    if min_inclusive:
        if min_value is not None and input_value < min_value:
            raise ValueError()
    else:
        if min_value is not None and input_value <= min_value:
            raise ValueError()

    # Check if outside less than restrictions
    if max_inclusive:
        if max_value is not None and input_value > max_value:
            raise ValueError()
    else:
        if max_value is not None and input_value >= max_value:
            raise ValueError()


def get_motors_from_inputs(
    throttle_input: float, steering_input: float
) -> tuple[float, float]:
    """Take a throttle and a steering input ranging from -100 to 100, and
    convert it into individual numbers for a left and right motor.

    Args:
        throttle_input: A number from -100 to 100 representing the amount of
            throttle, where higher positive values indicate driving faster
            forwards and lower negative values indicate driving faster
            backwards.
        steering_input: A number from -100 to 100 representing the sharpness
            and direction of the steering, where higher positive values
            indicate sharper turns right and lower negative values indicate
            sharper turns left.

    Returns:
        A tuple containing the speed percentage to set the left and right
            motors to, in that order.  Outputs range from -100 to 100 for each
            value in the tuple.

    Raises:
        ValueError: If either throttle_input or steering_input is outside the
            range of -100 to 100.
    """
    check_in_range(throttle_input, -100, 100, True, True)
    check_in_range(steering_input, -100, 100, True, True)

    left_motor_speed = abs(throttle_input) + steering_input
    right_motor_speed = abs(throttle_input) - steering_input

    if throttle_input < 0:
        left_motor_speed *= -1
        right_motor_speed *= -1

    return max(-100, min(100, left_motor_speed)), max(-100, min(100, right_motor_speed))


def get_rotations_from_distance(distance: float, wheel_diameter: float) -> float:
    """Get number of rotations from distance and diameter.  Distance and wheel
    diameter must be in the same units.

    Args:
        distance: The distance to travel.
        wheel_diameter: The diameter of the wheels.

    Returns:
        The amount of rotations to achieve the desired distance, rounded to 3 digits.

    Raises:
        ValueError: If distance or wheel_diameter are negative.
    """
    # Raise value errors
    check_in_range(distance, 0, None, True, True)
    check_in_range(wheel_diameter, 0, None, True, True)

    # Calculate turns
    circumference = wheel_diameter * math.pi
    rotations = distance / circumference
    actual_rotations = rotations / GEAR_RATIO
    return round(actual_rotations, 3)


def get_rotations_from_angle(
    diameter: float, width: float, angle_to_rotate: float
) -> float:
    """Get the number of rotations for the wheel to turn to rotate the robot be
    a certain amount of degrees.

    Args:
        diameter: The diameter of the wheels.
        width: The distance between the left and right wheels.
        angle_to_rotate: The angle to rotate, in degrees clockwise.

    Returns:
        The amount of rotations that should be applied to the left wheel (and
            the amount of rotations to apply in reverse to the right wheel) as a float.

    Raises:
        ValueError: If diameter or width are 0 or below.
    """
    # Raise value errors
    check_in_range(diameter, 0, None, False, True)
    check_in_range(width, 0, None, False, True)

    # Compute value
    wheel_circumference = diameter * math.pi
    angle_in_turns = angle_to_rotate / 360
    turning_circumference = width * math.pi
    arc_length = turning_circumference * angle_in_turns
    wheel_turns = arc_length / wheel_circumference
    return wheel_turns


def get_output_from_input_curve(
    input_value: float,
    neutral_deadzone: float,
    max_deadzone: float,
    min_deadzone: float,
    positive_base: float,
    negative_base: float,
) -> float:
    # todo: could the code here be more organized, and also docstring missing
    # Check parameter ranges
    check_in_range(input_value, -100, 100, True, True)
    check_in_range(neutral_deadzone, 0, 100, True, True)
    check_in_range(max_deadzone, 0, 100, True, True)
    check_in_range(min_deadzone, 0, 100, True, True)
    check_in_range(positive_base, 0, None, False, True)
    check_in_range(negative_base, 0, None, False, True)

    # Handle deadzones
    if -neutral_deadzone <= input_value <= neutral_deadzone:
        return 0
    elif 100 - max_deadzone <= input_value:
        return 100
    elif -100 + min_deadzone >= input_value:
        return -100

    # Get normalized value
    if input_value > 0:
        normalized_input_value = (input_value - neutral_deadzone) / (
            (100 - max_deadzone) - neutral_deadzone
        )
    elif input_value < 0:
        normalized_input_value = (input_value - (-100 + min_deadzone)) / (
            -neutral_deadzone - (-100 + min_deadzone)
        )
    else:
        normalized_input_value = 0

    # Handle input curve for linear functions
    if input_value > 0 and positive_base == 1:
        return normalized_input_value * 100
    elif input_value < 0 and negative_base == 1:
        return normalized_input_value * 100 - 100

    # Handle exponential functions
    if input_value > 0:
        exponential_value = (1 - positive_base**normalized_input_value) / (
            1 - positive_base
        )
        output_value = exponential_value * 100
        return output_value
    elif input_value < 0:
        negative_base = 1 / negative_base
        exponential_value = (1 - negative_base**normalized_input_value) / (
            1 - negative_base
        )
        output_value = exponential_value * 100 - 100
        return output_value

    return input_value


def calculate_rotation_sensor_offset(
    angle: float, multiplier: float, offset: float, max_add_turn: float
) -> float:
    """Get the actual value of the rotation sensor based on what it reads and
    the offsets.

    Args:
        angle: The angle that the sensor is reading.
        multiplier: The number to multiply by the reading.
        offset: The number to be added to the angle after multiplying.
        max_add_turn: The maximum angle to add a turn to, helping with carrying
            over the 360 degree limit, inclusive.

    Returns:
        The value that is actually applicable to the rotation sensor, based on
            the inputs, between 0 and 360.

    Raises:
        ValueError: If angle is not within a range of 0 - 360, inclusively.
    """
    # Raise value errors
    check_in_range(angle, 0, 360, True, True)

    # Handle adding a turn
    if angle <= max_add_turn:
        angle += 360

    # Handle multiplier and offset
    angle *= multiplier
    angle += offset

    # Return the final calculated value
    return angle % 360


def get_height_from_angle(
    lower_bars_angle: float,
    upper_bars_angle: float,
    arm_length: float,
    pivot_height: float,
    center_link_height: float,
) -> float:
    """Get the height of the end of a rotating arm from its angle.  Only works
    for double reverse 4 bar arms.

    Args:
        lower_bars_angle: The angle that the lower rotating arm is at, in
            degrees, between 0 and 180, where 0 represents directly vertical up
            and 180 represents vertically down.
        upper_bars_angle: The same as lower_bars_angle, but for the upper bars.
        arm_length: The length of the rotating arm, from the pivot to the end
            where height is being measured from.
        pivot_height: The height from the ground that the pivot point is.
        center_link_height: The distance between the farthest 2 bars connecting
            to the center link part.

    Returns:
        The height of the end of the rotating arm, in the same units as what
            was used for arm_length and pivot_height.

    Raises:
        ValueError: If either angle is not within the range of 0 to 180
            inclusively, or it arm_length, pivot_height, or center_link_height
            are not above 0.
    """
    # Check for values in range
    check_in_range(lower_bars_angle, 0, 180, True, True)
    check_in_range(upper_bars_angle, 0, 180, True, True)
    check_in_range(arm_length, 0, None, False, True)
    check_in_range(pivot_height, 0, None, False, True)
    check_in_range(center_link_height, 0, None, False, True)

    # Get arm distance from pivot
    lower_bars_angle_radians = degrees_to_radians(lower_bars_angle)
    upper_bars_angle_radians = degrees_to_radians(upper_bars_angle)

    # Get heights of each 4 bar lift
    lower_bars_height = math.cos(lower_bars_angle_radians) * arm_length
    upper_bars_height = math.cos(upper_bars_angle_radians) * arm_length

    # Get actual height with all data
    height = pivot_height + lower_bars_height + center_link_height + upper_bars_height
    return height


# endregion


# region Autonomous
# region Touchscreen selection menus
class TouchscreenSelection:
    """A class for some basic functions for a touchscreen selection menu,
    intended to be inherited by other classes, not instantiated."""

    def __init__(self) -> None:
        """Creates an empty choice confirmed instance variable."""
        self.choice_confirmed = False

    def draw_menu(self, clear_screen: bool) -> None:
        """Clear screen and draw the confirm selection button for the menu.

        Args:
            clear_screen: Should the screen be cleared or not.
        """
        # Clear the screen
        if clear_screen:
            brain.screen.clear_screen()

        # Draw the button
        self._draw_button(10, 190, 460, 40, Color.GREEN, "Confirm selection", False)

    def _draw_button(
        self,
        x: int,
        y: int,
        width: int,
        height: int,
        color: Color.DefinedColor,
        text: str,
        currently_selected: bool,
    ) -> None:
        """Draws a single button on the brain screen.

        Args:
            x: The x coordinate of the top left corner of the button.
            y: The y coordinate of the top left corner of the button.
            width: The width of the button.
            height: The height of the button.
            color: The color of the button.
            text: The text to write on the button.
            currently_selected: Whether the button has been selected.
        """
        # Pick right colour if currently selected
        if currently_selected:
            brain.screen.set_pen_color(color)
            brain.screen.set_fill_color(Color.TRANSPARENT)
        else:
            brain.screen.set_pen_color(Color.BLACK)
            brain.screen.set_fill_color(color)

        # Draw the actual button
        brain.screen.draw_rectangle(x, y, width, height)

        # Write the text
        center_x = x + (width / 2)
        center_y = y + (height / 2) - 5
        brain.screen.print_at(
            text,
            x=center_x - (brain.screen.get_string_width(text) / 2),
            y=center_y + (brain.screen.get_string_height(text) / 2),
            opaque=False,
        )

    def wait_for_selection(self):
        """Waits until the confirm button has been pressed."""
        while not self.choice_confirmed:
            wait(100)

    def screen_clicked(self):
        """Run code for whenever the screen is pressed."""
        # Get x and y
        click_x = brain.screen.x_position()
        click_y = brain.screen.y_position()

        # Check if the confirm button has been pressed
        if 10 <= click_x <= 470 and 190 <= click_y <= 230:
            controller.screen.clear_screen()
            controller.screen.set_cursor(1, 1)
            controller.screen.print("Selected")
            brain.screen.clear_screen()
            self.choice_confirmed = True
            disable_event_listeners()


class TwoOptionTouchscreenSelection(TouchscreenSelection):
    def __init__(
        self,
        left_button_name: str,
        left_button_id: str,
        left_button_colour: Color.DefinedColor,
        right_button_name: str,
        right_button_id: str,
        right_button_colour: Color.DefinedColor,
        auton_route_key: str,
    ) -> None:
        """A class for creating a touchscreen selection menu with 2 options.

        This class creates a two option touchscreen selection menu, inheriting
        the basic TouchscreenSelection class.  It allows the user to pick
        between 2 options, shows which is selected, and puts the id of
        whatever is chosen into the autonomous_routes dictionary.

        Args:
            left_button_name: The name to write on the left button.
            left_button_id: The identifier for the left button in
                autonomous_routes dict.
            left_button_colour: The colour for the left button.
            right_button_name: The name to write on the right button.
            right_button_id: The identifier for the right button in
                autonomous_routes dict.
            right_button_colour: The colour for the right button.
            auton_route_key: The key to use when storing the choice in the
                autonomous_routes dictionary.
        """
        # Call super init
        super().__init__()

        self.left_button_name = left_button_name
        self.left_button_id = left_button_id
        self.left_button_colour = left_button_colour

        self.right_button_name = right_button_name
        self.right_button_id = right_button_id
        self.right_button_colour = right_button_colour

        self.auton_route_key = auton_route_key
        self.button_selected = None

    def draw_menu(self, clear_screen: bool) -> None:
        """Draw the menu on the touchscreen.

        Args:
            clear_screen: Should the screen be cleared or not before drawing.
        """
        # Clear the screen
        if clear_screen:
            brain.screen.clear_screen()

        # Draw the buttons
        self._draw_button(
            10,
            10,
            220,
            160,
            self.left_button_colour,
            self.left_button_name,
            self.button_selected == self.left_button_id,
        )
        self._draw_button(
            250,
            10,
            220,
            160,
            self.right_button_colour,
            self.right_button_name,
            self.button_selected == self.right_button_id,
        )

        # Do all drawing for parent class
        super().draw_menu(False)

    def screen_clicked(self) -> None:
        """The function to run when the screen is clicked.

        First, calls the super screen clicked method to check if the confirm
        selection button was pressed.  After that, checks if either the left or
        the right buttons have been pressed.  If so, then the result is
        recorded into autonomous_routes dict, and the menu is redrawn to
        reflect that.
        """
        # Check parent class screen click
        super().screen_clicked()

        # Get x and y of click
        click_x = brain.screen.x_position()
        click_y = brain.screen.y_position()

        # Check the coordinates for a button press
        if 10 <= click_x <= 230 and 10 <= click_y <= 170:
            # Left button pressed
            self.button_selected = self.left_button_id
            self.draw_menu(True)
            autonomous_route[self.auton_route_key] = self.left_button_id
            return
        elif 250 <= click_x <= 470 and 10 <= click_y <= 170:
            # Right button pressed
            self.button_selected = self.right_button_id
            self.draw_menu(True)
            autonomous_route[self.auton_route_key] = self.right_button_id
            return

    def start_event_listeners(self) -> None:
        """Connects the screen clicked method to the event listener for screen
        presses."""
        on_screen_press["screen"] = self.screen_clicked


class FourOptionTouchscreenSelection(TouchscreenSelection):
    def __init__(
        self,
        top_left_name: str,
        top_left_id: str,
        top_left_colour: Color.DefinedColor,
        top_right_name: str,
        top_right_id: str,
        top_right_colour: Color.DefinedColor,
        bottom_left_name: str,
        bottom_left_id: str,
        bottom_left_colour: Color.DefinedColor,
        bottom_right_name: str,
        bottom_right_id: str,
        bottom_right_colour: Color.DefinedColor,
        auton_route_key: str,
    ) -> None:
        """A class for creating a touchscreen selection menu with 4 options.

        This class creates a four option touchscreen selection menu, inheriting
        the basic TouchscreenSelection class.  It allows the user to pick
        between four options, shows which is selected, and puts the id of
        whatever is chosen into the autonomous_routes dictionary.

        Args:
            top_left_name: The name to write on the top left button.
            top_left_id: The identifier for the top left button in
                autonomous_routes dict.
            top_left_colour: The colour for the top left button.
            top_right_name: The name to write on the top right button.
            top_right_id: The identifier for the top right button in
                autonomous_routes dict.
            top_right_colour: The colour for the top right button.
            bottom_left_name: The name to write on the bottom left button.
            bottom_left_id: The identifier for the bottom left button in
                autonomous_routes dict.
            bottom_left_colour: The colour for the bottom left button.
            bottom_right_name: The name to write on the bottom right button.
            bottom_right_id: The identifier for the bottom right button in
                autonomous_routes dict.
            bottom_right_colour: The colour for the bottom right button.
            auton_route_key: The key to use when storing the choice in the
                autonomous_routes dict.
        """
        # Call super init
        super().__init__()

        # Top left button
        self.top_left_name = top_left_name
        self.top_left_id = top_left_id
        self.top_left_colour = top_left_colour

        # Top right button
        self.top_right_name = top_right_name
        self.top_right_id = top_right_id
        self.top_right_colour = top_right_colour

        # Bottom left button
        self.bottom_left_name = bottom_left_name
        self.bottom_left_id = bottom_left_id
        self.bottom_left_colour = bottom_left_colour

        # Bottom right button
        self.bottom_right_name = bottom_right_name
        self.bottom_right_id = bottom_right_id
        self.bottom_right_colour = bottom_right_colour

        self.auton_route_key = auton_route_key
        self.button_selected = None

    def draw_menu(self, clear_screen: bool) -> None:
        """Draw the menu on the touchscreen.

        Args:
            clear_screen: Should the screen be cleared or not before drawing."""
        # Handle clearing the screen
        if clear_screen:
            brain.screen.clear_screen()

        # Handle drawing buttons
        self._draw_button(
            10,
            10,
            220,
            70,
            self.top_left_colour,
            self.top_left_name,
            self.button_selected == self.top_left_id,
        )
        self._draw_button(
            250,
            10,
            220,
            70,
            self.top_right_colour,
            self.top_right_name,
            self.button_selected == self.top_right_id,
        )
        self._draw_button(
            10,
            100,
            220,
            70,
            self.bottom_left_colour,
            self.bottom_left_name,
            self.button_selected == self.bottom_left_id,
        )
        self._draw_button(
            250,
            100,
            220,
            70,
            self.bottom_right_colour,
            self.bottom_right_name,
            self.button_selected == self.bottom_right_id,
        )

        # Do all drawing for parent class
        super().draw_menu(False)

    def screen_clicked(self) -> None:
        """The function to run when the screen is clicked.

        First, calls the super screen clicked method to check if the confirm
        selection button was pressed.  After that, checks if any of the buttons
        have been pressed.  If so, then the result is recorded into
        autonomous_routes dict, and the menu is redrawn to reflect that.
        """
        # Check if the confirm selection button was pressed
        super().screen_clicked()

        # Get the x and y of the click
        click_x = brain.screen.x_position()
        click_y = brain.screen.y_position()

        # Check the coordinates for a button press
        if 10 <= click_x <= 230 and 10 <= click_y <= 80:
            # Top left button pressed
            self.button_selected = self.top_left_id
            self.draw_menu(True)
            autonomous_route[self.auton_route_key] = self.top_left_id
        elif 250 <= click_x <= 470 and 10 <= click_y <= 80:
            # Top right button pressed
            self.button_selected = self.top_right_id
            self.draw_menu(True)
            autonomous_route[self.auton_route_key] = self.top_right_id
        elif 10 <= click_x <= 230 and 100 <= click_y <= 170:
            # Bottom left button pressed
            self.button_selected = self.bottom_left_id
            self.draw_menu(True)
            autonomous_route[self.auton_route_key] = self.bottom_left_id
        elif 250 <= click_x <= 470 and 100 <= click_y <= 170:
            # Bottom right button pressed
            self.button_selected = self.bottom_right_id
            self.draw_menu(True)
            autonomous_route[self.auton_route_key] = self.bottom_right_id

    def start_event_listeners(self) -> None:
        """Connects the screen clicked method to the event listener for screen
        presses."""
        on_screen_press["screen"] = self.screen_clicked


class SixOptionTouchscreenSelection(TouchscreenSelection):
    def __init__(
        self,
        top_left_name: str,
        top_left_id: str,
        top_left_colour: Color.DefinedColor,
        top_right_name: str,
        top_right_id: str,
        top_right_colour: Color.DefinedColor,
        middle_left_name: str,
        middle_left_id: str,
        middle_left_colour: Color.DefinedColor,
        middle_right_name: str,
        middle_right_id: str,
        middle_right_colour: Color.DefinedColor,
        bottom_left_name: str,
        bottom_left_id: str,
        bottom_left_colour: Color.DefinedColor,
        bottom_right_name: str,
        bottom_right_id: str,
        bottom_right_colour: Color.DefinedColor,
        auton_route_key: str,
    ) -> None:
        """A class for creating a touchscreen selection menu with 6 options.

        This class creates a six option touchscreen selection menu, inheriting
        the basic TouchscreenSelection class.  It allows the user to pick
        between six options arranged in 2 columns of 3, shows which is selected,
        and puts the id of whatever is chosen into the autonomous_routes
        dictionary.

        Args:
            top_left_name: The name to write on the top left button.
            top_left_id: The identifier for the top left button in
                autonomous_routes dict.
            top_left_colour: The colour for the top left button.
            top_right_name: The name to write on the top right button.
            top_right_id: The identifier for the top right button in
                autonomous_routes dict.
            top_right_colour: The colour for the top right button.
            middle_left_name: The name to write on the middle left button.
            middle_left_id: The identifier for the middle left button in
                autonomous_routes dict.
            middle_left_colour: The colour for the middle left button.
            middle_right_name: The name to write on the middle right button.
            middle_right_id: The identifier for the middle right button in
                autonomous_routes dict.
            middle_right_colour: The colour for the middle right button.
            bottom_left_name: The name to write on the bottom left button.
            bottom_left_id: The identifier for the bottom left button in
                autonomous_routes dict.
            bottom_left_colour: The colour for the bottom left button.
            bottom_right_name: The name to write on the bottom right button.
            bottom_right_id: The identifier for the bottom right button in
                autonomous_routes dict.
            bottom_right_colour: The colour for the bottom right button.
            auton_route_key: The key to use when storing the choice in the
                autonomous_routes dict.
        """
        # Call super init
        super().__init__()

        # Top row
        self.top_left_name = top_left_name
        self.top_left_id = top_left_id
        self.top_left_colour = top_left_colour

        self.top_right_name = top_right_name
        self.top_right_id = top_right_id
        self.top_right_colour = top_right_colour

        # Middle row
        self.middle_left_name = middle_left_name
        self.middle_left_id = middle_left_id
        self.middle_left_colour = middle_left_colour

        self.middle_right_name = middle_right_name
        self.middle_right_id = middle_right_id
        self.middle_right_colour = middle_right_colour

        # Bottom row
        self.bottom_left_name = bottom_left_name
        self.bottom_left_id = bottom_left_id
        self.bottom_left_colour = bottom_left_colour

        self.bottom_right_name = bottom_right_name
        self.bottom_right_id = bottom_right_id
        self.bottom_right_colour = bottom_right_colour

        self.auton_route_key = auton_route_key
        self.button_selected = None

    def draw_menu(self, clear_screen: bool) -> None:
        """Draw the menu on the touchscreen.

        Draws 6 buttons in 2 columns of 3 within a 480x180 pixel area with
        a 10 pixel margin around each button.

        Args:
            clear_screen: Should the screen be cleared or not before drawing.
        """
        # Handle clearing the screen
        if clear_screen:
            brain.screen.clear_screen()

        # Draw the buttons
        self._draw_button(
            10,
            10,
            220,
            40,
            self.top_left_colour,
            self.top_left_name,
            self.button_selected == self.top_left_id,
        )
        self._draw_button(
            250,
            10,
            220,
            40,
            self.top_right_colour,
            self.top_right_name,
            self.button_selected == self.top_right_id,
        )
        self._draw_button(
            10,
            70,
            220,
            40,
            self.middle_left_colour,
            self.middle_left_name,
            self.button_selected == self.middle_left_id,
        )
        self._draw_button(
            250,
            70,
            220,
            40,
            self.middle_right_colour,
            self.middle_right_name,
            self.button_selected == self.middle_right_id,
        )
        self._draw_button(
            10,
            130,
            220,
            40,
            self.bottom_left_colour,
            self.bottom_left_name,
            self.button_selected == self.bottom_left_id,
        )
        self._draw_button(
            250,
            130,
            220,
            40,
            self.bottom_right_colour,
            self.bottom_right_name,
            self.button_selected == self.bottom_right_id,
        )

        # Do all drawing for parent class
        super().draw_menu(False)

    def screen_clicked(self) -> None:
        """The function to run when the screen is clicked.

        First, calls the super screen clicked method to check if the confirm
        selection button was pressed.  After that, checks if any of the buttons
        have been pressed.  If so, then the result is recorded into
        autonomous_routes dict, and the menu is redrawn to reflect that.
        """
        # Check if the confirm selection button was pressed
        super().screen_clicked()

        # Get the x and y of the click
        click_x = brain.screen.x_position()
        click_y = brain.screen.y_position()

        # Check the coordinates for a button press
        if 10 <= click_x <= 230 and 10 <= click_y <= 50:
            # Top left button pressed
            self.button_selected = self.top_left_id
            self.draw_menu(True)
            autonomous_route[self.auton_route_key] = self.top_left_id
        elif 250 <= click_x <= 470 and 10 <= click_y <= 50:
            # Top right button pressed
            self.button_selected = self.top_right_id
            self.draw_menu(True)
            autonomous_route[self.auton_route_key] = self.top_right_id
        elif 10 <= click_x <= 230 and 70 <= click_y <= 110:
            # Middle left button pressed
            self.button_selected = self.middle_left_id
            self.draw_menu(True)
            autonomous_route[self.auton_route_key] = self.middle_left_id
        elif 250 <= click_x <= 470 and 70 <= click_y <= 110:
            # Middle right button pressed
            self.button_selected = self.middle_right_id
            self.draw_menu(True)
            autonomous_route[self.auton_route_key] = self.middle_right_id
        elif 10 <= click_x <= 230 and 130 <= click_y <= 170:
            # Bottom left button pressed
            self.button_selected = self.bottom_left_id
            self.draw_menu(True)
            autonomous_route[self.auton_route_key] = self.bottom_left_id
        elif 250 <= click_x <= 470 and 130 <= click_y <= 170:
            # Bottom right button pressed
            self.button_selected = self.bottom_right_id
            self.draw_menu(True)
            autonomous_route[self.auton_route_key] = self.bottom_right_id

    def start_event_listeners(self) -> None:
        """Connects the screen clicked method to the event listener for screen
        presses."""
        on_screen_press["screen"] = self.screen_clicked


# endregion


# region Low level autonomous functions
# region Drivetrain
heading_pid_stop = False
"""The variable used to signify to stop the heading PID."""


def test_heading_pid(pid_controller: PIDController | None = None) -> None:
    """Drive in a straight line and maintain heading with PID.

    Args:
        pid_controller: Optional, a PID controller to use, will use the
            HEADING_PID_CONTROLLER if one isn't provided.
    """
    # Get stop signal variable
    global heading_pid_stop
    heading_pid_stop = False

    # Reset encoders and timer
    left_drive_motors.reset_position()
    right_drive_motors.reset_position()
    previous_left_position = 0
    previous_right_position = 0
    robot_heading = 0
    pid_timer = Timer()
    pid_timer.clear()

    # Handle PID controller
    if pid_controller is None:
        pid_controller = HEADING_PID_CONTROLLER

    pid_controller.reset(pid_timer.time(MSEC))

    # PID loop
    while True:
        # Calculate current heading
        # todo: use IMU instead of all of this stuff
        left_motors_position = (
            _left_front_drive_motor.position(DEGREES)
            + _left_rear_drive_motor.position(DEGREES)
        ) / 2
        right_motors_position = (
            _right_front_drive_motor.position(DEGREES)
            + _right_rear_drive_motor.position(DEGREES)
        ) / 2
        delta_left = left_motors_position - previous_left_position
        delta_right = right_motors_position - previous_right_position
        distance_left = delta_left * GEAR_RATIO / 360 * DRIVE_WHEELS_DIAMETER * math.pi
        distance_right = (
            delta_right * GEAR_RATIO / 360 * DRIVE_WHEELS_DIAMETER * math.pi
        )
        angle_radians = (distance_left - distance_right) / ROBOT_WIDTH
        angle = radians_to_degrees(angle_radians)
        robot_heading += angle * 9 / 7
        previous_left_position = left_motors_position
        previous_right_position = right_motors_position

        # Get output from pid controller
        output = pid_controller.update(robot_heading, pid_timer.time(MSEC), 0)

        # Check if loop should exit
        if heading_pid_stop:
            break

        # Calculate power to give motors
        left_motor_power = 12 + output
        right_motor_power = 12 - output

        if left_motor_power > 12:
            right_motor_power = right_motor_power - (left_motor_power - 12)
            left_motor_power = 12

        if right_motor_power < -12:
            left_motor_power = left_motor_power + (-12 - right_motor_power)
            right_motor_power = -12

        # Spin motors
        left_drive_motors.spin(FORWARD, left_motor_power, VOLT)
        right_drive_motors.spin(FORWARD, right_motor_power, VOLT)

        wait(20)


def tune_heading_pid():
    """Create a tuning PID controller for test_heading_pid."""
    # Create the tuning controller
    tuning_controller = TunePIDController(
        "Heading",
        HEADING_KP,
        HEADING_KI,
        HEADING_KD,
        HEADING_START_I,
        HEADING_SIGN_FLIP,
        HEADING_MAX_ACCELERATION,
        0.001,
        0.0001,
        0.0001,
        0.1,
        10,
        HEADING_MIN_OUTPUT,
        HEADING_MAX_OUTPUT,
        0,
        15,
        0,
        0,
        0,
        test_heading_pid,
        stop_test_heading_pid,
    )
    tuning_controller.start_tuning()


def stop_test_heading_pid():
    global heading_pid_stop
    heading_pid_stop = True
    left_drive_motors.stop()
    right_drive_motors.stop()


# todo: add PID to this
def drive_cm(distance: float, speed: float) -> None:
    """Drive a distance at a set speed.

    Args:
        distance: The distance to drive in cm.
        speed: The speed to drive at as a percentage, from -100 to 100.

    Raises:
        ValueError: If distance is negative or speed is outside of range (-100
            to 100)
    """
    # Check input ranges
    check_in_range(distance, 0, None, True, True)
    check_in_range(speed, -100, 100, True, True)

    # Calculate rotations
    rotations = get_rotations_from_distance(distance, DRIVE_WHEELS_DIAMETER)

    # Spin motors
    if speed > 0:
        left_drive_motors.spin_for(FORWARD, rotations, TURNS, speed, PERCENT, False)
        right_drive_motors.spin_for(FORWARD, rotations, TURNS, speed, PERCENT, True)
    else:
        left_drive_motors.spin_for(REVERSE, rotations, TURNS, speed, PERCENT, False)
        right_drive_motors.spin_for(REVERSE, rotations, TURNS, speed, PERCENT, True)


# todo: use PID with this
def turn_angle(angle: float, speed: float) -> None:
    """Turn the robot to a specified angle.

    Args:
        angle: The angle to rotate in degrees clockwise.
        speed: The speed to rotate at.

    Raises:
        ValueError: If speed is not between -100 and 100 inclusively.
    """
    # Raise value errors
    check_in_range(speed, -100, 100, True, True)

    # Get rotations
    rotations = round(
        get_rotations_from_angle(DRIVE_WHEELS_DIAMETER, ROBOT_WIDTH, angle), 3
    )
    rotations *= TURNING_MULTIPLIER
    rotations /= GEAR_RATIO

    # Turn motors
    if speed > 0:
        left_drive_motors.spin_for(FORWARD, rotations, TURNS, speed, PERCENT, False)
        right_drive_motors.spin_for(REVERSE, rotations, TURNS, speed, PERCENT, True)
    else:
        left_drive_motors.spin_for(REVERSE, rotations, TURNS, speed, PERCENT, False)
        right_drive_motors.spin_for(FORWARD, rotations, TURNS, speed, PERCENT, True)


# endregion


# region Other
def set_arm_height(height: float, speed: float) -> None:
    """Moves the arm to the specified height.

    Args:
        height: The height to set the arm to, in CM.
        speed: The speed to move the arm at.

    Raises:
        ValueError: If speed is not in within range of -100 to 100, or if
            height is not within ARM_MIN_HEIGHT and ARM_MAX_HEIGHT inclusively.
    """
    # Raise value errors
    check_in_range(height, ARM_MIN_HEIGHT, ARM_MAX_HEIGHT, True, True)
    check_in_range(speed, -100, 100, True, True)

    while True:
        # Get height
        angle = arm_rotation.angle(DEGREES)
        angle = calculate_rotation_sensor_offset(
            angle,
            ROTATION_SENSOR_MULTIPLIER,
            ROTATION_SENSOR_OFFSET,
            ROTATION_SENSOR_MAX_ADD_TURN_ANGLE,
        )
        current_height = get_height_from_angle(
            angle,
            angle + UPPER_ARM_EXTRA_ANGLE_OFFSET,
            ROTATING_ARM_LENGTH,
            ARM_PIVOT_HEIGHT,
            ARM_CENTER_LINK_HEIGHT,
        )

        controller.screen.clear_screen()
        controller.screen.set_cursor(1, 1)
        controller.screen.print(current_height, precision=4)

        # Check if close enough
        if abs(current_height - height) <= CLOSE_ENOUGH_TOLERANCE:
            claw_arm_motors.stop()
            break

        # Check if within slow tolerance and adjust speed
        if abs(current_height - height) <= SLOW_SPEED_TOLERANCE:
            current_speed = SLOW_SPEED
        else:
            current_speed = speed

        # Move the motor in the right direction
        if current_height > height:
            claw_arm_motors.spin(REVERSE, current_speed, PERCENT)
        else:
            claw_arm_motors.spin(FORWARD, current_speed, PERCENT)

        wait(10, MSEC)


def close_claw() -> None:
    """Close the claw and hold it closed."""
    claw_motor.set_timeout(300)
    claw_motor.spin_for(REVERSE, 270, DEGREES, 100, PERCENT)
    claw_motor.stop(BRAKE)


def open_claw() -> None:
    """Open the claw fully."""
    claw_motor.set_timeout(300)
    claw_motor.spin_for(FORWARD, 270, DEGREES, 100, PERCENT)
    claw_motor.stop(BRAKE)


toggle_stop = False
"""The variable used to signify to force stop the toggle motor."""


def run_toggle(pid_controller: PIDController | None = None) -> None:
    """Run the toggle with PID.

    Args:
        pid_controller: Optional, a PID controller to use, will create a PID
            controller if one isn't provided.
    """
    # Create timer and reset encoder
    global toggle_stop
    toggle_stop = False
    toggle_motor.reset_position()
    pid_timer = Timer()
    pid_timer.clear()

    # Handle PID controller
    if pid_controller is None:
        pid_controller = TOGGLE_PID_CONTROLLER

    pid_controller.reset(pid_timer.time(MSEC))

    # PID loop
    while True:
        # Get output
        output = pid_controller.update(
            toggle_motor.position(DEGREES),
            pid_timer.time(MSEC),
            toggle_motor.velocity(RPM),
        )

        # Check for settled
        if pid_controller.is_settled() or toggle_stop or pid_timer.time(SECONDS) > 1:
            break

        # Power the motor
        toggle_motor.spin(FORWARD, output, VOLT)

        # Wait
        wait(50)

    toggle_motor.stop()


def tune_toggle_pid() -> None:
    """Create a tuning PID controller to tune the toggle PID."""
    # Create the tuning controller
    tuning_controller = TunePIDController(
        "Toggle",
        TOGGLE_KP,
        TOGGLE_KI,
        TOGGLE_KD,
        TOGGLE_START_I,
        TOGGLE_SIGN_FLIP,
        TOGGLE_MAX_ACCELERATION,
        0.001,
        0.0001,
        0.0001,
        10,
        10,
        -12,
        12,
        360,
        15,
        2,
        20,
        0,
        run_toggle,
        stop_toggle,
    )
    tuning_controller.start_tuning()


def stop_toggle() -> None:
    """Force the toggle to stop spinning."""
    global toggle_stop
    toggle_stop = True
    toggle_motor.stop()


# endregion
# endregion


# region PID
class PIDController:
    """A class to create a PID controller object, capable of calculating the
    PID output for a motor."""

    def __init__(
        self,
        kp: float,
        ki: float,
        kd: float,
        start_i: float,
        sign_flip_reset: bool,
        max_acceleration: float,
        min_value: float,
        max_value: float,
        setpoint: float,
        settled_tolerance: float,
        max_settled_speed: float,
        start_time: float,
    ) -> None:
        """Initializes the PIDController object.

        Creates a PID controller using all values provided, and creates
        variables for tracking states such as previous time, error, velocity,
        and more.

        Args:
            kp: The proportional constant for PID.
            ki: The integral constant for PID.
            kd: The derivative constant for PID.
            start_i: The maximum error at which to start accumulating error for
                the integral, and outside of this range the integral will be
                set to 0.  Set this value to 0 to disable this feature.
            sign_flip_reset: Whether or not to enable sign flip resets for the
                integral, where if the sign on the error changes (positive,
                negative, or 0), then the integral is set to 0.
            max_acceleration: The maximum speed to increase voltage my when
                accelerating, in volts per second.  Only applies to
                acceleration, not deceleration.
            min_value: The minimum output value.
            max_value: The maximum output value.
            setpoint: The target which the PID controller will use to calculate
                the error.
            settled_tolerance: The distance from the setpoint which counts as
                settled.
            max_settled_speed: The fastest speed that the motor can be spinning
                to be considered settled, in RPM.
            start_time: The time that the PID loop started, in milliseconds,
                using the same timer that will be used throughout the loop.

        Raises:
            ValueError: when min_value is not less than max_value, or when
                kp, ki, kd, start_i, max_acceleration, settled_tolerance,
                max_settled_speed, or start_time are negative.
        """
        # Raise errors for out of range values
        check_in_range(kp, 0, None, True, True)
        check_in_range(ki, 0, None, True, True)
        check_in_range(kd, 0, None, True, True)
        check_in_range(start_i, 0, None, True, True)
        check_in_range(max_acceleration, 0, None, True, True)
        check_in_range(min_value, None, max_value, True, False)
        check_in_range(settled_tolerance, 0, None, True, True)
        check_in_range(max_settled_speed, 0, None, True, True)
        check_in_range(start_time, 0, None, True, True)

        # Constants affecting output
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.start_i = start_i
        self.sign_flip_reset = sign_flip_reset
        self.max_acceleration = max_acceleration

        # Minimum and maximum output
        self.min_value = min_value
        self.max_value = max_value

        # Output target
        self.setpoint = setpoint
        self.settled_tolerance = settled_tolerance
        self.max_settled_speed = max_settled_speed

        # State tracking
        self.start_time = start_time
        self.previous_time = start_time
        self.previous_error = None
        self.previous_velocity = 0.0
        self.previous_output = 0.0
        self.integral = 0.0

    def _get_sign(self, value: float) -> str:
        """Output the sign of a value.

        Args:
            value: The value to check the sign for.

        Returns:
            str: + if the value is positive, - if the value is negative, or 0
                if the value is 0.
        """
        if value < 0:
            return "-"
        elif value > 0:
            return "+"
        else:
            return "0"

    def _calculate_pid(
        self, measurement: float, current_time: float
    ) -> tuple[float, float]:
        """Calculates the raw PID output and the new integral value without
        updating any state tracking variables.

        Args:
            measurement: The current measurement for the metric being adjusted
                with PID control.
            current_time: The current time in milliseconds.

        Returns:
            tuple[float, float]: The raw output value, and the updated integral
                value.

        Raises:
            ValueError: if current_time is less than self.previous_time.
        """
        # Raise value errors
        check_in_range(current_time, self.previous_time, None, True, True)

        # Get essential values
        error = self.setpoint - measurement
        delta_error = (
            error - self.previous_error if self.previous_error is not None else 0
        )
        delta_time = (current_time - self.previous_time) / 1000

        # Integral calculations
        new_integral = self.integral
        if self.start_i == 0 or abs(error) <= self.start_i:
            new_integral += error * delta_time
        elif self.start_i != 0 and abs(error) > self.start_i:
            new_integral = 0

        if (
            self.sign_flip_reset
            and self.previous_error is not None
            and self._get_sign(error) != self._get_sign(self.previous_error)
        ):
            new_integral = 0

        # Derivative calculations
        derivative = delta_error / delta_time if delta_time != 0 else 0

        # Calculate the final output
        output = self.kp * error + self.ki * new_integral + self.kd * derivative
        return output, new_integral

    def update(
        self, measurement: float, current_time: float, current_velocity: float
    ) -> float:
        """Updates the PID controller with a new point of measurement.

        First, gets the raw output and the updated integral from
        _calculate_pid().  The updates all state tracking variables.  Finally,
        clamps the output to within the min and max values, and applies the max
        acceleration rate, before returning that clamped output.

        Args:
            measurement: The new point of measurement for the metric being
                controlled with PID.
            current_time: The current time in milliseconds.
            current_velocity: The current velocity in RPM.

        Returns:
            float: The output, clamped to the correct output range.

        Raises:
            ValueError: if current_time is less than self.previous_time.
        """
        # Raise value errors
        check_in_range(current_time, self.previous_time, None, True, True)

        # Get raw output and new integral from pure calculation
        raw_output, new_integral = self._calculate_pid(measurement, current_time)

        # Handle max acceleration rate
        if self.max_acceleration != 0:
            max_value = min(
                self.previous_output
                + self.max_acceleration * (current_time - self.previous_time) / 1000,
                self.max_value,
            )
        else:
            max_value = self.max_value

        # Get clamped output
        output = max(self.min_value, min(max_value, raw_output))

        # Apply all state tracking updates
        self.integral = new_integral
        self.previous_time = current_time
        self.previous_error = self.setpoint - measurement
        self.previous_velocity = current_velocity
        self.previous_output = output

        # Clamp output to range and return clamped value
        return output

    def is_settled(self) -> bool:
        """Check if the motor is settled using the most recently recorded
        velocity and most recently recorded position.

        Returns:
            bool: true if settled, false otherwise.
        """
        # Make sure the first tick can't count as settled
        if self.previous_error is None:
            return False

        # Check if velocity and measurement are within range
        return (
            abs(self.previous_error) <= self.settled_tolerance
            and abs(self.previous_velocity) <= self.max_settled_speed
        )

    def reset(self, start_time: float) -> None:
        """Resets all state tracking variables to redo the PID loop.

        Args:
            start_time: The time in milliseconds that the PID is starting.

        Raises:
            ValueError: if start_time is negative.
        """
        # Raise value errors
        check_in_range(start_time, 0, None, True, True)

        self.start_time = start_time
        self.previous_time = start_time
        self.previous_error = None
        self.previous_velocity = 0.0
        self.previous_output = 0.0
        self.integral = 0.0


class TunePIDController(PIDController):
    """A class to create a tuning PID controller object, which behaves as a
    regular PIDController object, except with a tuning UI and extra stats
    printed to the controller screen."""

    def __init__(
        self,
        name: str,
        initial_kp: float,
        initial_ki: float,
        initial_kd: float,
        initial_start_i: float,
        initial_sign_flip_reset: bool,
        initial_max_acceleration: float,
        step_kp: float,
        step_ki: float,
        step_kd: float,
        step_start_i: float,
        step_max_acceleration: float,
        min_value: float,
        max_value: float,
        setpoint: float,
        step_setpoint: float,
        settled_tolerance: float,
        max_settled_speed: float,
        start_time: float,
        pid_function,
        end_test_function,
    ) -> None:
        """Create an instance of the TunePIDController class.

        Creates a PID controller using all values provided, and sets up an
        interactive UI for adjusting parameters and tuning the PID.

        Args:
            name: The name to display at the top of the UI.
            initial_kp: The value to start at for kp, the proportional
                constant.
            initial_ki: The value to start at for ki, the integral constant.
            initial_kd: The value to start at for kd, the derivative constant.
            initial_start_i: The value to start at for start_i, the point at
                which to start accumulating error for the integral.  If set to
                0, this feature is disabled and error is always accumulated.
            initial_sign_flip_reset: The value to start at for sign_flip_reset,
                which is whether or not to set integral to 0 when the sign of
                the error is changed.
            initial_max_acceleration: The initial value for the max
                acceleration in volts per second.
            step_kp: The amount to go up or down when adjusting kp.
            step_ki: The amount to go up or down when adjusting ki.
            step_kd: The amount to go up or down when adjusting kd.
            step_start_i: The amount to go up or down when adjusting start_i.
            step_max_acceleration: The amount to go up or down when adjusting
                max_acceleration.
            min_value: The minimum output value.
            max_value: The maximum output value.
            setpoint: The target point to use when calculating error.
            step_setpoint: The amount to go up or down when adjusting setpoint.
            settled_tolerance: The distance from setpoint which counts as
                settled.
            max_settled_speed: The maximum speed of the motor to count as settled
            start_time: The time that the PID loop started, in milliseconds.
            pid_function: The function to call to run the PID loop, function
                must have only one parameter, and that parameter must be pid
                controller object.
            end_test_function: The function to call when ending a test.  Should
                be a basic function that just stops any motors or other ongoing
                processes.

        Raises:
            ValueError: When min_value is equal to or greater than max_value,
                or if initial_kp, initial_ki, initial_kd, initial_start_i,
                initial_max_acceleration, step_kp, step_ki, step_kd,
                step_start_i, step_max_acceleration, step_setpoint,
                settled_tolerance, max_settled_speed, or start_time are
                negative.
        """
        # Raise value errors
        check_in_range(initial_kp, 0, None, True, True)
        check_in_range(initial_ki, 0, None, True, True)
        check_in_range(initial_kd, 0, None, True, True)
        check_in_range(initial_start_i, 0, None, True, True)
        check_in_range(initial_max_acceleration, 0, None, True, True)
        check_in_range(step_kp, 0, None, True, True)
        check_in_range(step_ki, 0, None, True, True)
        check_in_range(step_kd, 0, None, True, True)
        check_in_range(step_start_i, 0, None, True, True)
        check_in_range(step_max_acceleration, 0, None, True, True)
        check_in_range(min_value, None, max_value, True, False)
        check_in_range(step_setpoint, 0, None, True, True)
        check_in_range(settled_tolerance, 0, None, True, True)
        check_in_range(max_settled_speed, 0, None, True, True)
        check_in_range(start_time, 0, None, True, True)

        # Call super init
        super().__init__(
            initial_kp,
            initial_ki,
            initial_kd,
            initial_start_i,
            initial_sign_flip_reset,
            initial_max_acceleration,
            min_value,
            max_value,
            setpoint,
            settled_tolerance,
            max_settled_speed,
            start_time,
        )

        # Initialize instance variables
        self.name = name
        self.pid_function = pid_function
        self.end_test_function = end_test_function

        # Create the variables for displaying stuff on the screen
        self.cursor_row = 1
        self.row_to_display = 0
        self.row_names = [
            "kp",
            "ki",
            "kd",
            "start i",
            "sign flip",
            "max accel",
            "setpoint",
        ]
        self.row_values = [
            self.kp,
            self.ki,
            self.kd,
            self.start_i,
            self.sign_flip_reset,
            self.max_acceleration,
            self.setpoint,
        ]
        self.row_steps = [
            step_kp,
            step_ki,
            step_kd,
            step_start_i,
            "boolean",
            step_max_acceleration,
            step_setpoint,
        ]
        self.row_min_values = [0, 0, 0, 0, None, 0, None]

        # Data tracking variables
        self.max_overshoot = None
        self.settled_time = None
        self.settled_error = None

    def draw_ui(self) -> None:
        """Draw the PID tuning UI.

        Draws a basic UI for adjusting PID settings.  Allows using the
        controller to view the current values and adjust them for kp, ki, kd,
        start i, sign flip reset, and setpoint.  Only shows 3 rows at a time on
        the screen.  After displaying everything, creates event listeners on
        buttonUp, buttonDown, buttonRight, buttonLeft, and buttonA to make the
        UI interactive.
        """
        # Create the rows to display
        rows = [self.name]

        for i in range(len(self.row_names)):
            if isinstance(self.row_values[i], float):
                decimal_digits = len(str(self.row_steps[i]).split(".")[1])
                text = "{:." + str(decimal_digits) + "f}"
                text = text.format(self.row_values[i]).rstrip("0")
                rows.append(self.row_names[i] + " " + str(text))
            else:
                rows.append(self.row_names[i] + " " + str(self.row_values[i]))

        # Handle adding cursor
        rows[self.cursor_row] = "*" + rows[self.cursor_row]

        # Print all the data
        controller.screen.clear_screen()

        controller.screen.set_cursor(1, 1)
        controller.screen.print(rows[self.row_to_display])

        controller.screen.set_cursor(2, 1)
        controller.screen.print(rows[self.row_to_display + 1])

        controller.screen.set_cursor(3, 1)
        controller.screen.print(rows[self.row_to_display + 2])

        # Create event listeners
        disable_event_listeners()
        on_button_presses["button_down"] = self.scroll_down
        on_button_presses["button_up"] = self.scroll_up
        on_button_presses["button_right"] = self.increase_value
        on_button_presses["button_left"] = self.decrease_value
        on_button_presses["button_a"] = self.run_test

    def scroll_down(self) -> None:
        """Scroll down on the screen."""
        # Adjust cursor row
        self.cursor_row = min(self.cursor_row + 1, len(self.row_names))

        # Change row to display if cursor more than 2 lines away
        self.row_to_display = max(self.row_to_display, self.cursor_row - 2)

        self.draw_ui()

    def scroll_up(self) -> None:
        """Scroll up on the screen."""
        # Adjust cursor row
        self.cursor_row = max(self.cursor_row - 1, 0)

        # Change row to display if cursor above the row to display
        self.row_to_display = min(self.row_to_display, self.cursor_row)

        # Prevent the cursor from being in the row for the name
        if self.cursor_row == 0:
            self.cursor_row = 1

        self.draw_ui()

    def increase_value(self) -> None:
        """Increase the selected value by its step value."""
        # Check if boolean, use cursor row - 1 to handle first row being name
        if self.row_steps[self.cursor_row - 1] == "boolean":
            self.row_values[self.cursor_row - 1] = True
        else:
            self.row_values[self.cursor_row - 1] += self.row_steps[self.cursor_row - 1]

        self.draw_ui()

    def decrease_value(self) -> None:
        """Decrease the selected value by its step value, without going below
        the minimum value."""
        # Check if boolean, use cursor row - 1 to handle first row being name
        if self.row_steps[self.cursor_row - 1] == "boolean":
            self.row_values[self.cursor_row - 1] = False
        else:
            self.row_values[self.cursor_row - 1] -= self.row_steps[self.cursor_row - 1]

        # Prevent from going under the min value
        if self.row_min_values[self.cursor_row - 1] is not None:
            self.row_values[self.cursor_row - 1] = max(
                self.row_values[self.cursor_row - 1],
                self.row_min_values[self.cursor_row - 1],
            )

        self.draw_ui()

    def run_test(self) -> None:
        """Run a test with the specified values from the tuning UI.

        Disables all other event listeners and sets up an event listener to
        buttonB to end the test.  Then gets all constants from the testing UI,
        creates a thread for printing data, and executes the pid function.
        """
        # Adjust event listeners
        disable_event_listeners()
        on_button_presses["button_b"] = self.end_test

        # Get values back from UI
        (
            self.kp,
            self.ki,
            self.kd,
            self.start_i,
            self.sign_flip_reset,
            self.max_acceleration,
            self.setpoint,
        ) = self.row_values

        # Enable printing
        self.print_thread = Thread(self.print_data)

        # Execute the function
        self.pid_function(self)

    def reset(self, start_time: float) -> None:
        """Resets all state tracking variables to redo PID loop.

        Args:
            start_time: The time that the PID loop starts.

        Raises:
            ValueError: If start_time is negative.
        """
        # Raise value errors
        check_in_range(start_time, 0, None, True, True)

        # Reset everything that super resets
        super().reset(start_time)

        # Reset tracking values
        self.max_overshoot = None
        self.settled_time = None
        self.settled_error = None

    def print_data(self):
        """Prints all data for tuning at a rate of 4hz.

        Prints data about setpoint, current position, error, time elapsed, max
        overshoot, settled or not, and error and time when settled.  Only
        prints 4 times a second to prevent slowing down everything from the
        controller.  Intended to be ran as a thread, since it will start an
        infinite loop with zero break condition.
        """
        while True:
            controller.screen.clear_screen()

            controller.screen.set_cursor(1, 1)
            controller.screen.print(
                (self.setpoint - self.previous_error),
                "/",
                self.setpoint,
                " (e=",
                self.previous_error,
                ")",
                sep="",
            )

            controller.screen.set_cursor(2, 1)
            controller.screen.print(
                (self.previous_time - self.start_time),
                "ms (",
                self.max_overshoot,
                " max over)",
                sep="",
            )

            controller.screen.set_cursor(3, 1)
            if self.is_settled():
                controller.screen.print(
                    "settle ",
                    self.settled_time,
                    " (e=",
                    self.settled_error,
                    ")",
                    sep="",
                )
            else:
                controller.screen.print("Not settled")

            wait(250)

    def update(
        self, measurement: float, current_time: float, current_velocity: float
    ) -> float:
        """Update the PID loop and the PID tuning data with a new point of
        measurement.

        First, takes the values provided, and gives them to the PIDController
        output, to calculate the output value and update all state tracking
        variables.  Second, calculates the error and max overshoot.  Third,
        displays all of that data, as well as data about settled time, current
        position, and more on the controller screen.  Ends with returning the
        output to be given to the motor.

        Args:
            measurement: The point of measurement to be added.
            current_time: The time of the measurement, in ms.
            current_velocity: The current velocity, in RPM.

        Returns:
            float: The output to be given to the motor.

        Raises:
            ValueError: If current_time is less that self.previous_time
        """
        # Raise value errors
        check_in_range(current_time, self.previous_time, None, True, True)

        # Get the output
        output = super().update(measurement, current_time, current_velocity)

        # Get the error for displaying
        error = self.setpoint - measurement

        # Handle max overshoot
        if self.max_overshoot is None or -error > self.max_overshoot:
            self.max_overshoot = -error

        # Handle settled data
        if self.settled_time is None and self.is_settled():
            self.settled_time = current_time - self.start_time
            self.settled_error = error

        # Return the calculated output
        return output

    def end_test(self):
        """End the running test by killing the print data thread, calling the
        end test function and redrawing the UI."""
        # Call the end test function
        self.end_test_function()

        self.print_thread.stop()

        # Draw the UI
        self.draw_ui()

    def start_tuning(self):
        """Start the tuning UI."""
        self.draw_ui()


TOGGLE_PID_CONTROLLER = PIDController(
    TOGGLE_KP,
    TOGGLE_KI,
    TOGGLE_KD,
    TOGGLE_START_I,
    TOGGLE_SIGN_FLIP,
    TOGGLE_MAX_ACCELERATION,
    -12,
    12,
    360,
    2,
    20,
    0,
)
HEADING_PID_CONTROLLER = PIDController(
    HEADING_KP,
    HEADING_KI,
    HEADING_KD,
    HEADING_START_I,
    HEADING_SIGN_FLIP,
    HEADING_MAX_ACCELERATION,
    HEADING_MIN_OUTPUT,
    HEADING_MAX_OUTPUT,
    0,
    0,
    0,
    0,
)

# endregion


# region Autonomous routes
def auton_left():
    """The autonomous route for scoring on the left."""
    run_toggle()
    run_toggle()
    drive_cm(10, 25)
    set_arm_height(35, 25)
    turn_angle(-65, 25)
    drive_cm(55, 25)
    wait(50)
    drive_cm(4, -25)
    turn_angle(5, 25)
    set_arm_height(25, 25)
    open_claw()
    wait(250)
    drive_cm(30, -50)


def auton_right():
    """The autonomous route for scoring on the right."""
    run_toggle()
    run_toggle()
    drive_cm(10, 25)
    set_arm_height(35, 25)
    turn_angle(65, 25)
    drive_cm(55, 25)
    wait(250)
    drive_cm(9, -25)
    # turn_angle(-5, 25)
    set_arm_height(23, 25)
    open_claw()
    wait(250)
    drive_cm(30, -50)


def skills():
    """The autonomous route for skills."""
    run_toggle()
    run_toggle()
    drive_cm(10, 25)
    set_arm_height(35, 25)
    turn_angle(65, 25)
    drive_cm(55, 25)
    wait(250)
    drive_cm(9, -25)
    # turn_angle(-5, 25)
    set_arm_height(23, 25)
    open_claw()
    wait(250)
    drive_cm(30, -50)

    # Skills
    wait(250)
    turn_angle(-80, 25)
    drive_cm(100, 25)


# endregion


# region Autonomous route selection and running
def select_autonomous_route() -> None:
    """Runs the menus required to select the autonomous route."""
    controller.screen.clear_screen()
    controller.screen.set_cursor(1, 1)
    controller.screen.print("Select auton")

    menu = FourOptionTouchscreenSelection(
        "Score left",
        "left",
        Color.YELLOW,
        "Score right",
        "right",
        Color.YELLOW,
        "Skills",
        "skills",
        Color.GREEN,
        "None",
        "none",
        Color.ORANGE,
        "route",
    )
    menu.start_event_listeners()
    menu.draw_menu(True)
    menu.wait_for_selection()


def autonomous() -> None:
    """Control all functionality required for the autonomous period."""
    if autonomous_route["route"] == "left":
        auton_left()
    elif autonomous_route["route"] == "right":
        auton_right()
    elif autonomous_route["route"] == "skills":
        skills()
    else:
        do_nothing_callback()


# endregion
# endregion


# region User control
def control_drivetrain() -> None:
    """Handle user control for the drivetrain."""
    # Get actual inputs using input curve
    drive_input = get_output_from_input_curve(
        controller.axis3.position(),
        DRIVE_NEUTRAL_DEADZONE,
        DRIVE_MAX_DEADZONE,
        DRIVE_MIN_DEADZONE,
        DRIVE_POSITIVE_BASE,
        DRIVE_NEGATIVE_BASE,
    )
    steer_input = get_output_from_input_curve(
        controller.axis1.position(),
        STEER_NEUTRAL_DEADZONE,
        STEER_MAX_DEADZONE,
        STEER_MIN_DEADZONE,
        STEER_POSITIVE_BASE,
        STEER_NEGATIVE_BASE,
    )

    # Handle multipliers to limit speed
    drive_input *= DRIVE_SPEED_MULTIPLIER
    steer_input *= STEER_SPEED_MULTIPLIER

    # Get speed for each motor based on drive and steer input
    left_motor_speed, right_motor_speed = get_motors_from_inputs(
        drive_input, steer_input
    )

    # Control left drive motors
    if left_motor_speed == 0:
        left_drive_motors.stop()
    else:
        left_drive_motors.spin(FORWARD, left_motor_speed, PERCENT)

    # Control right drive motors
    if right_motor_speed == 0:
        right_drive_motors.stop()
    else:
        right_drive_motors.spin(FORWARD, right_motor_speed, PERCENT)


def control_arm() -> None:
    """Handle user control the arm and claw connected to the arm."""
    # Arm movement
    if controller.buttonL2.pressing() and not controller.buttonR2.pressing():
        claw_arm_motors.spin(FORWARD, ARM_SPEED, PERCENT)
    elif controller.buttonR2.pressing() and not controller.buttonL2.pressing():
        claw_arm_motors.spin(REVERSE, ARM_SPEED, PERCENT)
    else:
        claw_arm_motors.stop()

    # Claw movement
    if controller.buttonL1.pressing() and not controller.buttonR1.pressing():
        close_claw()
    elif controller.buttonR1.pressing() and not controller.buttonL1.pressing():
        open_claw()


def user_control() -> None:
    """Handle all functionality required for the user control period."""
    # Create timer object
    timer = Timer()

    on_button_presses["button_a"] = run_toggle

    # While loop
    while True:
        # Reset timer
        timer.clear()

        # Run control functions
        control_drivetrain()
        control_arm()

        # Limit loop speed at 50hz
        wait(max(20 - timer.time(), 1))


# endregion


# region Testing mode


# region Test mode menu classes
class SelectionHandler:
    """Handles creating a numerical selection menu."""

    test_menu_data = {}  # noqa: RUF012
    """This is the master dictionary with all data saved for test mode menus.
    The keys should be in the following format:

    key = **test_function_name_property_name**

    Where test_function_name is the final function of the menu, and property_name
    is the name of the property to store."""

    def __init__(
        self,
        min_value: float,
        max_value: float,
        step: float,
        default_value: float,
        name: str,
        test_function_name: str,
        next_function,
        previous_function,
    ) -> None:
        """Initialize the SelectionHandler object.

        Args:
            min_value: The minimum numeric value of the selection menu.
            max_value: The maximum numeric value of the selection menu.
            step: The amount to step by for each up or down input.
            default_value: The default value when starting the selection menu.
            name: The name to display for the selection menu, and to use as the
                property for the key in the menu data dictionary.
            test_function_name: The name of the final function that this menu
                is input for, used for the key in the menu data dictionary.
            next_function: The function to call if button A is pressed.
            previous_function: The function to call if button B is pressed.
        """
        # Create all instance variables.
        self.min_value = min_value
        self.max_value = max_value
        self.step = step
        self.name = name
        self.test_function_name = test_function_name
        self.next_function = next_function
        self.previous_function = previous_function

        # Get full key name
        self.full_key = test_function_name + "_" + name

        # Set current value to the correct value
        if self.full_key in SelectionHandler.test_menu_data:
            self.current_value = SelectionHandler.test_menu_data[self.full_key]
        else:
            self.current_value = default_value
            SelectionHandler.test_menu_data[self.full_key] = self.current_value

    def add_number(self) -> None:
        """Add step to the current value, but stay below the maximum value."""
        self.current_value += self.step
        self.current_value = min(self.current_value, self.max_value)
        SelectionHandler.test_menu_data[self.full_key] = self.current_value
        self.print_info()

    def subtract_number(self) -> None:
        """Subtract step from the current value, but stay above the minimum
        value.
        """
        self.current_value -= self.step
        self.current_value = max(self.current_value, self.min_value)
        SelectionHandler.test_menu_data[self.full_key] = self.current_value
        self.print_info()

    def start_event_listeners(self) -> None:
        """Creates event listeners for controller buttons."""
        disable_event_listeners()
        on_button_presses["button_a"] = self.next_menu
        on_button_presses["button_b"] = self.previous_menu
        on_button_presses["button_up"] = self.add_number
        on_button_presses["button_down"] = self.subtract_number

    def next_menu(self) -> None:
        """Move to the next menu."""
        if self.next_function is not None:
            disable_event_listeners()
            self.next_function()

    def previous_menu(self) -> None:
        """Move to the previous menu."""
        if self.previous_function is not None:
            disable_event_listeners()
            self.previous_function()

    def print_info(self) -> None:
        """Print all info to the controller screen."""
        # Clear screen
        controller.screen.clear_screen()

        # Print current info
        controller.screen.set_cursor(1, 1)
        controller.screen.print(self.name)
        controller.screen.set_cursor(2, 1)
        controller.screen.print(self.current_value)


class RunTestMenu:
    """A class for creating objects to handle running test functions and going back to previous menus."""

    def __init__(
        self, name: str, test_function, test_function_parameters, back_function
    ) -> None:
        """Initialize a RunTestMenu object.

        Args:
            name: What to print on the controller screen
            test_function: The callback for the function to run a test.  Must be synchronous to work properly.
            test_function_parameters: A tuple with parameters to be passed to the test function, or None to pass no parameters.
            back_function: The callback to run the function for the previous menu.
        """
        # Initialize the values
        self.name = name
        self.test_function = test_function
        self.test_function_parameters = test_function_parameters
        self.back_function = back_function

    def start_event_listeners(self) -> None:
        """Create event listeners for buttons A and B"""
        # Get rid of old event listeners
        disable_event_listeners()

        # Create new event listeners
        on_button_presses["button_a"] = self.run_test
        on_button_presses["button_b"] = self.previous_menu

    def draw_ui(self) -> None:
        """Write the test name on the screen."""
        # Clear the screen
        controller.screen.clear_screen()

        # Write the name on the screen
        controller.screen.set_cursor(1, 1)
        controller.screen.print(self.name)

    def run_test(self) -> None:
        """Run the test function."""
        # Print status
        self.draw_ui()
        controller.screen.set_cursor(2, 1)
        controller.screen.print("Test running")

        # Run the test
        if self.test_function_parameters is not None:
            self.test_function(*self.test_function_parameters)
        else:
            self.test_function()

        # Print status
        self.draw_ui()
        controller.screen.set_cursor(2, 1)
        controller.screen.print("No test running")

    def previous_menu(self):
        """Go back to the previous menu."""
        disable_event_listeners()
        self.back_function()


class ListSelectionMenu:
    """A class for creating menus that allow scrolling through a list of choices and picking which function to run next."""

    def __init__(self, name: str, options, back_function) -> None:
        """Instantiates a ListSelectionMenu object.

        Args:
            name: The name to display at the top of the menu.
            options: A list of all the options to choose from.  Each list entry is a row on the list to choose from.  Each entry should be a 2 value tuple, where the first value is a string representing the name to use on the screen, and the second value is the callback for the function to run if selected.
            back_function: The function callback to return to the previous menu.
        """
        # Create instance variables for parameters
        self.name = name
        self.options = options
        self.back_function = back_function

        # Screen scroll tracking variables
        self.cursor_row = 1
        self.row_displayed = 0

    def start_event_listeners(self) -> None:
        """Clear existing event listeners and create new ones for up, down, a, and b."""
        # Clear old event listeners
        disable_event_listeners()

        # Create new event listener
        on_button_presses["button_up"] = self.scroll_up
        on_button_presses["button_down"] = self.scroll_down
        on_button_presses["button_a"] = self.select_option
        on_button_presses["button_b"] = self.previous_menu

    def draw_ui(self) -> None:
        """Draw the list selection UI."""
        # Get all rows
        rows = [self.name]
        for i in range(len(self.options)):
            rows.append(self.options[i][0])

        # Handle adding cursor
        rows[self.cursor_row] = "*" + rows[self.cursor_row]

        # Do all displaying on screen
        controller.screen.clear_screen()

        controller.screen.set_cursor(1, 1)
        controller.screen.print(rows[self.row_displayed])

        controller.screen.set_cursor(2, 1)
        controller.screen.print(rows[self.row_displayed + 1])

        controller.screen.set_cursor(3, 1)
        controller.screen.print(rows[self.row_displayed + 2])

    def scroll_down(self) -> None:
        """Move the cursor down by one row, and scroll the screen if necessary."""
        # Move the cursor up
        self.cursor_row = min(self.cursor_row + 1, len(self.options))

        # Prevent cursor from being below screen
        self.row_displayed = max(self.row_displayed, self.cursor_row - 2)

        # Redraw UI
        self.draw_ui()

    def scroll_up(self) -> None:
        """Move the cursor up by one row, and scroll the screen if necessary."""
        # Move the cursor down
        self.cursor_row = max(self.cursor_row - 1, 0)

        # Prevent cursor from being above screen
        self.row_displayed = min(self.row_displayed, self.cursor_row)

        # Prevent cursor from being on row with name
        if self.cursor_row == 0:
            self.cursor_row = 1

        # Redraw the screen
        self.draw_ui()

    def select_option(self) -> None:
        """Run the function for the selected option."""
        # Stop any more events
        disable_event_listeners()

        # Run desired function
        self.options[self.cursor_row - 1][1]()

    def previous_menu(self) -> None:
        """Go back to the previous menu."""
        disable_event_listeners()
        self.back_function()


# endregion


# region Test mode start UI
def start_testing_mode() -> None:
    """Starts the mode for testing robot functionality, and routes between user
    control or autonomous testing."""
    # Clear screen and print testing message
    controller.screen.clear_screen()
    controller.screen.set_cursor(1, 1)
    controller.screen.print("Testing mode")

    wait(1, SECONDS)

    # Handle menu
    menu = ListSelectionMenu(
        "Testing mode",
        [
            ("Auto", select_auto_test_mode),
            ("Driving", test_driver_control),
            ("PID tuning", select_pid_to_tune),
        ],
        do_nothing_callback,
    )
    menu.start_event_listeners()
    menu.draw_ui()


def select_auto_test_mode() -> None:
    """Select the autonomous testing mode to use."""
    menu = ListSelectionMenu(
        "Auto mode",
        [("Low level", select_low_level_test), ("Full route", test_autonomous_route)],
        start_testing_mode,
    )
    menu.start_event_listeners()
    menu.draw_ui()


def select_low_level_test() -> None:
    """Let the user select a low level function to test from a list."""
    menu = ListSelectionMenu(
        "Low level test",
        [
            ("Drive cm", test_drive_cm_a_distance_menu),
            ("Turn angle", test_turn_angle_a_angle),
            ("Set arm height", test_set_arm_height_a_height),
            ("Open claw", test_open_claw),
            ("Close claw", test_close_claw),
            ("Toggle", test_toggle),
            ("Heading", test_heading_pid),
        ],
        select_auto_test_mode,
    )
    menu.start_event_listeners()
    menu.draw_ui()


def test_autonomous_route() -> None:
    """Select and then run an autonomous route."""
    select_autonomous_route()
    wait(5, SECONDS)
    autonomous()


def test_driver_control() -> None:
    """A basic function for starting driver control test mode."""
    # Print the info
    controller.screen.clear_screen()
    controller.screen.set_cursor(1, 1)
    controller.screen.print("Driving mode")

    # Enable driver control
    user_control()


def select_pid_to_tune() -> None:
    """Select the PID to tune."""
    menu = ListSelectionMenu(
        "PID tuning",
        [("Toggle", tune_toggle_pid), ("Heading", tune_heading_pid)],
        start_testing_mode,
    )
    menu.start_event_listeners()
    menu.draw_ui()


# endregion


# region Test drive cm
def test_drive_cm_a_distance_menu() -> None:
    """Get the distance for test_drive_cm"""
    # Start menu
    menu = SelectionHandler(
        0,
        100,
        5,
        25,
        "distance",
        "test_drive_cm",
        test_drive_cm_b_speed_menu,
        select_low_level_test,
    )
    menu.print_info()
    menu.start_event_listeners()


def test_drive_cm_b_speed_menu() -> None:
    """Get the speed for test_drive_cm"""
    # Start menu
    menu = SelectionHandler(
        -100,
        100,
        5,
        25,
        "speed",
        "test_drive_cm",
        test_drive_cm,
        test_drive_cm_a_distance_menu,
    )
    menu.print_info()
    menu.start_event_listeners()


def test_drive_cm() -> None:
    """Run drive_cm with the selected values."""
    # Get data
    distance = SelectionHandler.test_menu_data["test_drive_cm_distance"]
    speed = SelectionHandler.test_menu_data["test_drive_cm_speed"]

    # TODO: Switch this to OOP with a start/back selection function
    # Print info
    controller.screen.clear_screen()
    controller.screen.set_cursor(1, 1)
    controller.screen.print(str(distance) + ", " + str(speed))

    # Create state variable
    button_a_previously_pressed = True
    button_b_previously_pressed = True

    # Create input loop
    while True:
        if controller.buttonA.pressing() and not button_a_previously_pressed:
            drive_cm(distance, speed)
        elif controller.buttonB.pressing() and not button_b_previously_pressed:
            test_drive_cm_b_speed_menu()
            return

        # Update states
        button_a_previously_pressed = controller.buttonA.pressing()
        button_b_previously_pressed = controller.buttonB.pressing()

        # Set to 50hz loop
        wait(20)


# endregion


# region Test turn angle
def test_turn_angle_a_angle() -> None:
    """Get the angle for test_turn_angle."""
    # Start menu
    menu = SelectionHandler(
        -360,
        360,
        15,
        90,
        "angle",
        "test_turn_angle",
        test_turn_angle_b_speed,
        select_low_level_test,
    )
    menu.print_info()
    menu.start_event_listeners()


def test_turn_angle_b_speed() -> None:
    """Get the speed for test_turn_angle."""
    # Start menu
    menu = SelectionHandler(
        -100,
        100,
        5,
        25,
        "speed",
        "test_turn_angle",
        test_turn_angle,
        test_turn_angle_a_angle,
    )
    menu.print_info()
    menu.start_event_listeners()


def test_turn_angle() -> None:
    """Run turn_angle with the selected values."""
    # Get values
    angle = SelectionHandler.test_menu_data["test_turn_angle_angle"]
    speed = SelectionHandler.test_menu_data["test_turn_angle_speed"]

    # Print info
    controller.screen.clear_screen()
    controller.screen.set_cursor(1, 1)
    controller.screen.print(str(angle) + ", " + str(speed))

    # Create state variables
    button_a_previously_pressed = True
    button_b_previously_pressed = True

    # Create input loop
    while True:
        if controller.buttonA.pressing() and not button_a_previously_pressed:
            turn_angle(angle, speed)
        elif controller.buttonB.pressing() and not button_b_previously_pressed:
            test_turn_angle_b_speed()
            return

        # Update states
        button_a_previously_pressed = controller.buttonA.pressing()
        button_b_previously_pressed = controller.buttonB.pressing()

        # Set to 50hz loop
        wait(20)


# endregion


# region Test set arm height
def test_set_arm_height_a_height() -> None:
    """Get the height to move the arm to."""
    menu = SelectionHandler(
        ARM_MIN_HEIGHT,
        ARM_MAX_HEIGHT,
        5,
        25,
        "height",
        "test_set_arm_height",
        test_set_arm_height_b_speed,
        select_low_level_test,
    )
    menu.print_info()
    menu.start_event_listeners()


def test_set_arm_height_b_speed() -> None:
    """Get the speed to move the arm at."""
    menu = SelectionHandler(
        -100,
        100,
        5,
        25,
        "speed",
        "test_set_arm_height",
        test_set_arm_height,
        test_set_arm_height_a_height,
    )
    menu.print_info()
    menu.start_event_listeners()


def test_set_arm_height() -> None:
    """Run set_arm_height with the previously selected values."""
    # Get values
    height = SelectionHandler.test_menu_data["test_set_arm_height_height"]
    speed = SelectionHandler.test_menu_data["test_set_arm_height_speed"]

    # Print info
    controller.screen.clear_screen()
    controller.screen.set_cursor(1, 1)
    controller.screen.print(str(height) + ", " + str(speed))

    # Create state variables
    button_a_previously_pressed = True
    button_b_previously_pressed = True

    # Create input loop
    while True:
        if controller.buttonA.pressing() and not button_a_previously_pressed:
            set_arm_height(height, speed)
        elif controller.buttonB.pressing() and not button_b_previously_pressed:
            test_set_arm_height_b_speed()
            return

        # Update states
        button_a_previously_pressed = controller.buttonA.pressing()
        button_b_previously_pressed = controller.buttonB.pressing()

        # Set to 50hz loop
        wait(20)


# endregion
# endregion


# region Test claw and toggle
def test_open_claw() -> None:
    """Test function for opening the claw."""
    menu = RunTestMenu("Open claw", open_claw, None, select_low_level_test)
    menu.start_event_listeners()
    menu.draw_ui()


def test_close_claw() -> None:
    """Test function for closing the claw."""
    menu = RunTestMenu("Close claw", close_claw, None, select_low_level_test)
    menu.start_event_listeners()
    menu.draw_ui()


def test_toggle() -> None:
    """Test function for spinning the toggle."""
    menu = RunTestMenu("Toggle", run_toggle, None, select_low_level_test)
    menu.start_event_listeners()
    menu.draw_ui()


# endregion

# region AI vision testing code
# todo: actually do something with this stuff

DISTANCE_FROM_CENTER = in_to_cm(5)


def get_tag_relative_position(x, y, width, height, distance_from_center):
    x_angle = (74 / 320) * x - 37
    sensor_distance = 450 / max(width, height) - 2.5
    inner_triangle_angle = 90 + x_angle
    robot_distance = math.sqrt(
        (distance_from_center**2)
        + (sensor_distance**2)
        - (
            2
            * distance_from_center
            * sensor_distance
            * math.cos(degrees_to_radians(inner_triangle_angle))
        )
    )
    inner_robot_angle = math.asin(
        (math.sin(degrees_to_radians(inner_triangle_angle)) / robot_distance)
        * sensor_distance
    ) / (math.pi / 180)
    robot_angle = -1 * inner_robot_angle + 90
    return robot_distance, robot_angle


def turn_to_tag(tag_id: int) -> None:
    tags = ai_vision.take_snapshot(AiVision.ALL_TAGS)

    # Find the tag with the correct id
    tag_exists = False
    tag_x = None
    tag_y = None
    tag_width = None
    tag_height = None
    for tag in tags:
        if tag.id == tag_id:
            tag_exists = True
            tag_x = tag.x
            tag_y = tag.y
            tag_width = tag.width
            tag_height = tag.height

    # Get the distance and angle to drive
    distance, angle = get_tag_relative_position(
        tag_x, tag_y, tag_width, tag_height, DISTANCE_FROM_CENTER
    )

    # Check if found tag
    controller.screen.clear_screen()
    controller.screen.set_cursor(1, 1)
    controller.screen.print(tag_exists)

    # Turn the correct angle
    # turn_angle(angle, 25)

    # Drive the correct distance
    # drive_cm(distance, 25)


# endregion


# region Starting program code
def pre_autonomous() -> None:
    """The code to run before the autonomous period, but called after the
    competition object is created."""
    # Create the event listeners
    create_event_listeners()

    # Get the autonomous route
    select_autonomous_route()


if __name__ == "__main__":
    # Create objects
    brain = Brain()
    controller = Controller(PRIMARY)
    _right_front_drive_motor: Motor = Motor(Ports.PORT1, GearSetting.RATIO_18_1, False)
    _right_rear_drive_motor: Motor = Motor(Ports.PORT3, GearSetting.RATIO_18_1, False)
    right_drive_motors: MotorGroup = MotorGroup(
        _right_front_drive_motor, _right_rear_drive_motor
    )
    _left_front_drive_motor: Motor = Motor(Ports.PORT2, GearSetting.RATIO_18_1, True)
    _left_rear_drive_motor: Motor = Motor(Ports.PORT4, GearSetting.RATIO_18_1, True)
    left_drive_motors: MotorGroup = MotorGroup(
        _left_front_drive_motor, _left_rear_drive_motor
    )
    claw_motor: Motor = Motor(Ports.PORT8, GearSetting.RATIO_18_1, True)
    """The motor that opens and closes the claw, forward will open claw."""
    _claw_arm_motor_right = Motor(Ports.PORT5, GearSetting.RATIO_36_1, True)
    _claw_arm_motor_left = Motor(Ports.PORT6, GearSetting.RATIO_36_1, False)
    claw_arm_motors: MotorGroup = MotorGroup(
        _claw_arm_motor_right, _claw_arm_motor_left
    )
    """The motor group that changes the height of the arm that the claw is on,
    forward will lift the arm up."""
    toggle_motor: Motor = Motor(Ports.PORT9, GearSetting.RATIO_18_1, False)
    # arm_rotation = Rotation(Ports.PORT9)
    ai_vision = AiVision(Ports.PORT11)

    # Check mode
    wait(500)
    if controller.buttonA.pressing() and controller.buttonB.pressing():
        testing = True
    else:
        testing = False

    if not testing:
        # select_autonomous_route_b_exists(True)
        # select_scoring_direction(True)
        competition = Competition(user_control, autonomous)
        pre_autonomous()
        # select_autonomous_route_a_team(True)
        # select_autonomous_route()
    else:
        create_event_listeners()
        # start_testing_mode()
        test_heading_pid()
        # create_event_listeners()
        # test_run_menu()
        # tune_toggle_pid()
        # run_toggle_pid()
        # pid_control_toggle()
        # auton_right()
        # auton_left()
        # turn_to_tag(4)
# endregion
