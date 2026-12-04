from vex import Inertial, RotationUnits

class InertialWrapper(Inertial):
    '''
    ### Wraps the Inertial class to add scaling correction

    API matches that of Inertial with a couple of helper functions added.

    Upon creation a scale factor must be provided along with the port number. This is the correction that needs to \\
    be aplied to get the correct reading. E.g. if a robot it turned 360 degrees and the gyro reads 355 degrees, then \\
    the scale factor should be 360 / 355 (or 1.0141). Another way to determine this is to use a rroutine such as \\
    SmartDrive.turn_for() to turn the robot by 360 degrees. The resulting error in heading will be the inverse of \\
    the scale factor, meaning that if the robot turns by 365 degrees when instructed to turn 360 degrees, the scale \\
    factor is 365 / 360 (or 1.0139). In practice we would use several turns, say 10, in both directions as the error \\
    becomes more visible and easy to measure.

    ### Arguments
        port: port number
        gyro_scale: this is the READOUT scale factor needed to produce the correct reading for a given robot turn

    ### Returns
        Instance of InertialWrapper
    '''

    class TurnDirection:
        '''
        ### Enum representing turn directions (note VEX does not support Enum or IntEnum)
        '''
        CLOSEST = 0
        UNWIND = 1
        LEFT = 2
        RIGHT = 3

    class Cardinal:
        '''
        ### Enum representing cardinal directions (note VEX does not support Enum or IntEnum)

        Inclusion rules:\\
        North: [315, 360) U [0, 45)\\
        East: [45, 135)\\
        South: [135, 225)\\
        West: [225, 315)
        '''
        NORTH = 0
        EAST = 1
        SOUTH = 2
        WEST = 3

    def __init__(self, port, gyro_scale):
        super().__init__(port)
        self.gyro_scale = gyro_scale
    
    def gyro_scale_raadout(self):
        '''
        ### Returns the gyro scale factor

        Use this when e.g. interacting with the base Inertial class (rather than the InertialWrapper class)
        '''
        return self.gyro_scale

    def gyro_scale_turn(self):
        '''
        ### Retunr inverse of gyro scale factor

        This is useful for correcting SmartDrive turns if SmartDrive is passed the base Inertial class
        '''
        return 1.0 / self.gyro_scale

    def rotation(self, units = RotationUnits.DEG):
        '''
        ### Returns corrected rotation
        '''
        return super().rotation(units) * self.gyro_scale

    def heading(self, units = RotationUnits.DEG):
        '''
        ### Returns corrected heading
        '''
        return InertialWrapper.to_heading(self.rotation(units))

    def angle(self, units = RotationUnits.DEG):
        '''
        ### Returns corrected angle
        '''
        return InertialWrapper.to_angle(self.rotation(units))

    def cardinal(self) -> int:
        '''
        ### Returns the cardinal direction corresponding to the current heading

        Lower of range is inclusive, upper is exclusive for each cardinal direction.\\
        North: [315, 360) U [0, 45)\\
        East: [45, 135)\\
        South: [135, 225)\\
        West: [225, 315)
        '''
        return InertialWrapper.to_cardinal(self.rotation())
    
    def set_rotation(self, value, units=RotationUnits.DEG):
        '''
        ### Sets the Inertial rotation to the value specified while correcting for scale factor
        '''
        if units is not RotationUnits.DEG:
            raise NotImplementedError("InertialWrapper.set_rotation(): Units must be in degrees")
        rotation = value / self.gyro_scale
        return super().set_rotation(rotation, RotationUnits.DEG)
    
    def set_heading(self, value, units=RotationUnits.DEG):
        '''
        ### Sets the Inertial heading to the value specified while correcting for scale factor
        '''
        if units is not RotationUnits.DEG:
            raise NotImplementedError("InertialWrapper.set_rotation(): Units must be in degrees")
        angle = InertialWrapper.to_angle(value)
        return self.set_rotation(angle, RotationUnits.DEG)

    @staticmethod
    def to_heading(rotation: float) -> float:
        '''
        ### Helper function to reduce a continues rotation value to a heading

        Used when you want to convert the raw rotation reading that can be in the range [-inf, +inf] \\
        to an absolute heading in the range [0, 360) degrees
        '''
        # FIXME: Should we use heading = 0.0 or heading -= 360.0?
        heading = rotation % 360.0
        if heading >= 360.0: heading = 0.0
        return heading

    @staticmethod
    def to_angle(rotation: float) -> float:
        '''
        ### Helper function to reduce a continues rotation value to an angle

        Used when you want to convert the raw rotation reading that can be in the range [-inf, +inf] \\
        to an absolute angle in the range (-180, 180] degrees
        '''
        # FIXME: Check boundary condition when modulo operation results in exactly 360.0
        angle = rotation % 360.0
        if (angle > 180.0): angle -= 360.0
        return angle

    @staticmethod
    def to_cardinal(rotation: float) -> int:
        '''
        ### Helper function to convert a rotation value to a cardinal direction

        Used when you want to determine the cardinal direction corresponding to a given rotation.

        Lower of range is inclusive, upper is exclusive for each cardinal direction.\\
        North: [315, 360) U [0, 45)\\
        East: [45, 135)\\
        South: [135, 225)\\
        West: [225, 315)
        '''
        heading = InertialWrapper.to_heading(rotation)
        if (heading >= 315 or heading < 45.0):
            return InertialWrapper.Cardinal.NORTH
        elif (heading >= 45 and heading < 135):
            return InertialWrapper.Cardinal.EAST
        elif (heading >= 135 and heading < 225):
            return InertialWrapper.Cardinal.SOUTH
        else:
            return InertialWrapper.Cardinal.WEST
    
    def calc_angle_to_rotation(self, rotation: float) -> float:
        '''
        ### Helper function to calculate the angle to an absolute rotation

        Used when you want to determine how far the robot needs to turn to point to a given rotation. \\
        Return value is an angle in the range [-180, 180]. This assumes you want to turn the shortest \\
        distance to the rotation (ie not the long way around)

        ### Arguments
            rotation: in degrees

        ### Returns
            Angle to rotation
        '''
        current_rotation = self.rotation()
        delta_rotation = rotation - current_rotation
        return delta_rotation

    def calc_angle_to_heading(self, heading: float) -> float:
        '''
        ### Helper function to calculate the angle to an absolute heading

        Used when you want to determine how far the robot needs to turn to point to a given heading. \\
        Return value is an angle in the range [-180, 180]. This assumes you want to turn the shortest \\
        distance to the heading (ie not the long way around)

        ### Arguments
            heading: in degrees

        ### Returns
            Angle to heading
        '''
        current_heading = self.heading()
        delta_heading = heading - current_heading
        delta_angle = InertialWrapper.to_angle(delta_heading)
        return delta_angle

    def calc_rotation_at_heading(self, heading: float, direction = TurnDirection.CLOSEST) -> float:
        '''
        ### Helper function to calculate the inertial sensor rotation value for a given heading

        As the robot turns, the rotation will keep increasing, unlike heading that resets to zero every \\
        360 degrees. This means that to determine the sensor reading for a given heading we will need \\
        to back-calculate the rotation value

        Turn direction semantics:
        - CLOSEST: shortest turn to the heading, resulting delta is in the range (-180, 180]
        - UNWIND: returns the rotation congruent with the heading that is closest to zero, in the range \\
        (-180, 180], unwinding any accumulated full turns
        - LEFT: force a left (counter-clockwise, decreasing rotation) turn, delta in the range (-360, 0]
        - RIGHT: force a right (clockwise, increasing rotation) turn, delta in the range [0, 360)

        ### Arguments
            heading: in degrees
            direction: TurnDirection enum value indicating which direction to turn (CLOSEST, UNWIND, LEFT, RIGHT)

        ### Returns
            Sensor rotation reading at that heading
        '''

        if direction == InertialWrapper.TurnDirection.UNWIND:
            # Rotation value congruent with the target heading that is closest to zero
            return InertialWrapper.to_angle(heading)

        current_rotation = self.rotation()
        current_heading = InertialWrapper.to_heading(current_rotation)

        delta_heading = heading - current_heading
        delta_angle = InertialWrapper.to_angle(delta_heading)

        if direction == InertialWrapper.TurnDirection.LEFT:
            if delta_angle > 0.0:
                delta_angle -= 360.0
        elif direction == InertialWrapper.TurnDirection.RIGHT:
            if delta_angle < 0.0:
                delta_angle += 360.0
        elif direction != InertialWrapper.TurnDirection.CLOSEST:
            raise ValueError("InertialWrapper.calc_rotation_at_heading(): Invalid direction")

        new_rotation = current_rotation + delta_angle

        return new_rotation

    @staticmethod
    def calc_angle_from_closest_cardinal(rotation: float) -> float:
        '''
        ### Helper function to calculate the angle from the closest cardinal direction

        ### Arguments
            rotation: in degrees

        ### Returns
            Angle from the closest cardinal direction
        '''
        heading =InertialWrapper.to_heading(rotation)

        if heading < 45:
            return heading
        elif heading < 135:
            return heading - 90
        elif heading < 225:
            return heading - 180
        elif heading < 315:
            return heading - 270
        else:
            return heading - 360
