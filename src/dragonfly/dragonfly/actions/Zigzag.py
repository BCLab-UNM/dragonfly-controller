#!/usr/bin/env python3
import math
import numpy as np

INITIAL_HEADING = [0.0, 1.0]  # North
DEFAULT_ANGLE_DEGREES = 30.0
BASE_VELOCITY = 3  # Same straight line scale as Sketch, halved by navigate()
MAX_ZIGZAG_DURATION = 1800  # s
MAX_ZIGZAG_DISTANCE = 5000  # m


def magnitude(vector):
    return np.linalg.norm(vector)


def unitary(vector):
    vector_magnitude = magnitude(vector)
    if vector_magnitude == 0:
        return np.array(vector, dtype=float)
    return np.array(vector, dtype=float) / vector_magnitude


def rotate_vector(vector, angle):
    rotation_matrix = np.array([[np.cos(angle), -np.sin(angle)],
                                [np.sin(angle), np.cos(angle)]])
    return np.dot(rotation_matrix, vector)


def distance_to_segment(point, start, end):
    segment = end - start
    length_squared = np.dot(segment, segment)
    if length_squared == 0:
        return magnitude(point - start)
    fraction = min(1.0, max(0.0, np.dot(point - start, segment) / length_squared))
    return magnitude(point - (start + fraction * segment))


def interpolate_crossing(threshold, previous_position, previous_value, position, value):
    if previous_value == value or not math.isfinite(previous_value) or not math.isfinite(value):
        fraction = 0.5
    else:
        fraction = min(1.0, max(0.0, (threshold - previous_value) / (value - previous_value)))
    return previous_position + (position - previous_position) * fraction


def calculate_gradient(readings):
    if len(readings) < 3:
        return None
    matrix = [[position[0], position[1], 1.0] for position, _ in readings]
    values = [value for _, value in readings]
    solution, _, rank, _ = np.linalg.lstsq(matrix, values, rcond=None)
    gradient = solution[:2]
    if rank < 3 or magnitude(gradient) == 0 or not np.all(np.isfinite(gradient)):
        return None
    return unitary(gradient)


def valid_angle_degrees(angle_degrees):
    return math.isfinite(angle_degrees) and 0 < angle_degrees < 90


class Zigzag:
    """
    Single drone boundary zigzag, in local metres (x east, y north).

    Flies INITIAL_HEADING until the reading goes above threshold (the start), then flies straight legs at +/- angle
    to the estimated boundary direction, keeping the plume on the left: inside, the leg heads right (out); outside,
    left (in). Each leg runs offset metres past the crossing before turning back across, so a straight boundary is
    crossed every 2 * offset. The boundary direction is the chord between the last two crossings.

    A leg that runs 2 * offset without reaching the boundary turns towards it on Sketch's polygon (lambda steps with a
    sqrt(lambda) exterior angle, a circle of radius offset). Once that turn faces the last crossing, or after a full
    turn, it heads back to the crossing, as Sketch does, and re-estimates the boundary from the reading gradient.

    Finishes once armed (a crossing more than 2 * offset from the start) and back within offset of the start, or the
    boundary between two crossings passes within offset of it, or after MAX_ZIGZAG_DURATION or MAX_ZIGZAG_DISTANCE.
    """

    FIND_EDGE = 0
    TRACKING = 1
    COMPLETE = 2

    def __init__(self, distance_sqrt_lambda, lambda_value, threshold, angle_degrees):
        self.distance_sqrt_lambda = distance_sqrt_lambda
        self.distance_lambda = distance_sqrt_lambda * math.sqrt(lambda_value)
        self.turn_step = math.sqrt(lambda_value)
        self.threshold = threshold
        self.angle = math.radians(angle_degrees)
        self.max_leg = 2 * distance_sqrt_lambda

        self.state = self.FIND_EDGE
        self.heading = unitary(INITIAL_HEADING)
        self.tangent = None
        self.side = 1  # +1 heading in (left of the boundary direction), -1 heading out (right)
        self.position = None
        self.value = None
        self.inside = None
        self.travelled = 0.0
        self.starting_location = None
        self.armed = False
        self.crossings = []
        self.readings = []
        self.leg_start_distance = 0.0
        self.search_distance = None
        self.searched_angle = 0.0
        self.returning = False

    def update(self, position, value, elapsed_seconds):
        position = np.array(position, dtype=float)
        if self.position is not None:
            self.travelled += magnitude(position - self.position)
        previous_position = self.position
        previous_value = self.value
        self.position = position
        self.value = value
        was_inside = self.inside
        self.inside = value > self.threshold
        if self.state == self.TRACKING and math.isfinite(value):
            self.readings.append((position, value))

        if self.state != self.COMPLETE and (elapsed_seconds > MAX_ZIGZAG_DURATION or self.travelled > MAX_ZIGZAG_DISTANCE):
            self.state = self.COMPLETE

        if self.state == self.FIND_EDGE and self.inside:
            self.encounter(position if previous_position is None else
                           interpolate_crossing(self.threshold, previous_position, previous_value, position, value))
        elif self.state == self.TRACKING:
            if was_inside is not None and was_inside != self.inside:
                self.crossing(interpolate_crossing(self.threshold, previous_position, previous_value, position, value))
            if self.state == self.TRACKING:
                self.track(position)

        return self.velocity()

    def encounter(self, crossing_point):
        self.state = self.TRACKING
        self.starting_location = crossing_point
        self.tangent = rotate_vector(self.heading, -math.pi / 2)
        self.crossings.append(crossing_point)
        self.start_leg(1)

    def crossing(self, crossing_point):
        chord = crossing_point - self.crossings[-1]
        if magnitude(chord) > self.distance_sqrt_lambda / 2:
            self.tangent = unitary(chord)
        elif self.returning:
            # The search came back without finding the boundary: estimate it from the gradient of the readings since
            # the last crossing, keeping the plume on the left.
            gradient = calculate_gradient(self.readings)
            if gradient is None:
                self.tangent = rotate_vector(self.heading, -self.side * math.pi / 2)
            else:
                self.tangent = rotate_vector(gradient, -math.pi / 2)
        self.readings = self.readings[-1:]
        if self.armed and distance_to_segment(self.starting_location, self.crossings[-1], crossing_point) < self.distance_sqrt_lambda:
            self.state = self.COMPLETE
        self.crossings.append(crossing_point)
        if magnitude(crossing_point - self.starting_location) > 2 * self.distance_sqrt_lambda:
            self.armed = True
        self.search_distance = None
        self.searched_angle = 0.0
        self.returning = False
        self.heading = rotate_vector(self.tangent, self.side * self.angle)

    def track(self, position):
        distance_to_start = magnitude(position - self.starting_location)
        if self.armed and distance_to_start < self.distance_sqrt_lambda:
            self.state = self.COMPLETE
        else:
            desired_side = -1 if self.inside else 1
            if desired_side != self.side:
                if magnitude(position - self.crossings[-1]) >= self.distance_sqrt_lambda:
                    self.start_leg(desired_side)
            elif self.leg_length() > self.max_leg:
                self.search()

    def leg_length(self):
        return self.travelled - self.leg_start_distance

    def start_leg(self, side):
        self.side = side
        self.leg_start_distance = self.travelled
        self.search_distance = None
        self.searched_angle = 0.0
        self.returning = False
        self.heading = rotate_vector(self.tangent, self.side * self.angle)

    def search(self):
        if self.returning:
            self.heading = unitary(self.crossings[-1] - self.position)
        elif self.search_distance is None or self.travelled - self.search_distance >= self.distance_lambda:
            self.tangent = rotate_vector(self.tangent, self.side * self.turn_step)
            self.searched_angle += self.turn_step
            self.search_distance = self.travelled
            self.heading = rotate_vector(self.tangent, self.side * self.angle)
            if self.searched_angle >= 2 * math.pi or self.facing_crossing():
                self.returning = True
                self.heading = unitary(self.crossings[-1] - self.position)

    def facing_crossing(self):
        to_crossing = unitary(self.crossings[-1] - self.position)
        return self.searched_angle > 0 and np.dot(self.heading, to_crossing) > math.cos(self.turn_step)

    def complete(self):
        return self.state == self.COMPLETE

    def velocity(self):
        if self.complete():
            return np.zeros(2)
        return self.heading * BASE_VELOCITY
