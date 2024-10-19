#!/usr/bin/env python3
import math
import rx
import rx.operators as ops
import numpy as np

from geometry_msgs.msg import TwistStamped
from dragonfly_messages.msg import LatLon, PositionVector, SemaphoreToken
from .ActionState import ActionState

EARTH_CIRCUMFERENCE = 40008000

def createLatLon(latitude, longitude):
    return LatLon(latitude=latitude, longitude=longitude, relative_altitude=0.0)

def latlon_plus_meters(position, offset):
    longitude = position.longitude + ((offset[0]) / (math.cos(math.radians(position.latitude)) * (EARTH_CIRCUMFERENCE / 360)))
    latitude = position.latitude + ((offset[1]) / (EARTH_CIRCUMFERENCE / 360))
    return createLatLon(latitude, longitude)

def magnitude(vector):
    return np.linalg.norm(vector)

def difference_in_meters(one, two):
    return [
        ((one.longitude - two.longitude) * (EARTH_CIRCUMFERENCE / 360) * math.cos(math.radians(one.latitude))),
        ((one.latitude - two.latitude) * (EARTH_CIRCUMFERENCE / 360))
    ]

def rotate_vector(vector, angle):
    rotation_matrix = np.array([[np.cos(angle), -np.sin(angle)],
                                [np.sin(angle), np.cos(angle)]])
    return np.dot(rotation_matrix, vector)

def unitary(vector):
    vector_magnitude = np.linalg.norm(vector)
    if vector_magnitude == 0 and vector[0] == 0:
        return vector
    return np.array([vector[0] / vector_magnitude, vector[1] / vector_magnitude])

def calculate_turn_center(token, distance_lambda):
    direction_vector = [token.x, token.y]
    rotated_direction_vector = rotate_vector(direction_vector, token.a)

    opposite = np.array(unitary(rotated_direction_vector)) * (distance_lambda / 2) # lambda / 2

    hypotenuse = np.array(unitary(rotate_vector(rotated_direction_vector, math.pi / 2))) * ((distance_lambda / 2) / math.sin(token.a / 2))

    center_offset = opposite + hypotenuse

    center = latlon_plus_meters(token.position, center_offset)

    return center

class ReadingPosition:

    def __init__(self, latitude, longitude, value, oracle_gradient):
        self.latitude = latitude
        self.longitude = longitude
        self.value = value
        self.oracle_gradient = oracle_gradient

    def __str__(self):
        return f"{self.latitude} {self.longitude}, v:{self.value}"

    def __eq__(self, other):
        return self.latitude == other.latitude and self.longitude == other.longitude and self.value == other.value

class ZigZagAction:
    SAMPLE_RATE = 0.1
    SKETCH_STARTING_THRESHOLD = 20 # m

    def __init__(self, id, log_publisher, logger, local_setvelocity_publisher, distance_sqrt_lambda, lambda_value, drone_stream_factory, position_vector_publisher, threshold):
        self.log_publisher = log_publisher
        self.logger = logger
        self.local_setvelocity_publisher = local_setvelocity_publisher
        self.id = id
        self.distance_sqrt_lambda = distance_sqrt_lambda
        self.lambda_value = lambda_value
        self.distance_lambda = self.distance_sqrt_lambda * lambda_value / math.sqrt(lambda_value)
        self.started = False
        self.encountered = False
        self.starting_location = createLatLon(0, 0)
        self.threshold = threshold
        self.ros_subscriptions = []
        self.drone_stream_factory = drone_stream_factory
        self.position_vector_publisher = position_vector_publisher

        self.navigate_subscription = rx.empty().subscribe()


        self.started = False

        self.status = ActionState.WORKING

    def navigate(self, input):

        twist = TwistStamped()

        for vector in input:
            twist.twist.linear.x += vector[0] / 2
            twist.twist.linear.y += vector[1] / 2

        self.local_setvelocity_publisher.publish(twist)

    @staticmethod
    def format_velocities(twist):
        return [
            twist.twist.linear.x,
            twist.twist.linear.y
        ]

    def step(self):
        if not self.started:
            self.started = True

            self.logger.info("Subscribing...")

            self.navigate_subscription = self.setup_subject(self.id).subscribe(
                lambda position_reading: self.zigzag(position_reading)
            )

        return self.status

    def zigzag(self, position_reading):
        if not self.encountered:
            self.navigate([0, 1])
            if position_reading.value < self.threshold:
                self.encountered = True
                self.starting_location = position_reading.position
        else:
            if magnitude(difference_in_meters(position_reading.position, self.starting_location)) > (2 * self.distance_sqrt_lambda):
                self.armed = True

            distance_to_start = magnitude(difference_in_meters(position_reading.position, self.starting_location))
            if self.armed and distance_to_start < self.distance_sqrt_lambda:
                self.end_zigzag()

            if position_reading.value > self.threshold:
                self.turn(position_reading, -1) # Right
            else:
                self.turn(position_reading, 1) #Left

    def turn(self, position_reading, direction):
        pass

    def end_zigzag(self):
        self.status = ActionState.SUCCESS

    def setup_subject(self, drone):

        drone_streams = self.drone_stream_factory.get_drone(drone)

        position_subject = drone_streams.get_position().pipe(
            ops.timestamp()
        )
        velocity_subject = drone_streams.get_velocity().pipe(
            ops.timestamp()
        )
        co2_subject = drone_streams.get_co2().pipe(
            ops.timestamp()
        )

        def create_reading_position(co2_timestamp, position_timestamp, velocity_timestamp):
            position = position_timestamp[0]
            twist = velocity_timestamp[0]
            velocity = [
                twist.twist.linear.x,
                twist.twist.linear.y
            ]
            co2 = co2_timestamp[0]
            time_delta = co2_timestamp[1] - position_timestamp[1]
            # print(time_delta.total_seconds())
            updated_position = latlon_plus_meters(position, (time_delta.total_seconds() * np.array(velocity)))
            return ReadingPosition(updated_position.latitude, updated_position.longitude, co2.ppm, co2.gradient)

        return co2_subject.pipe(
            ops.with_latest_from(position_subject, velocity_subject),
            ops.map(lambda tuple: create_reading_position(tuple[0], tuple[1], tuple[2]))
        )

    def calculate_turn(self, partner_position, self_position, position_vector):
        center = calculate_turn_center(position_vector, self.distance_lambda)

        self_center = difference_in_meters(center, self_position)
        self_center_distance = magnitude(self_center)
        partner_center_distance = magnitude(difference_in_meters(center, partner_position))

        base_velocity = 3

        if self_center_distance > partner_center_distance:
            velocity = base_velocity
        else:
            velocity = (self_center_distance / partner_center_distance) * base_velocity

        vector_to_center = unitary(self_center)

        starting_position = difference_in_meters(center, position_vector.position)
        angle = math.atan2(self_center[1], self_center[0]) - math.atan2(starting_position[1], starting_position[0])

        rotated_vector = rotate_vector([position_vector.x, position_vector.y], angle)

        forward_force = np.array(rotated_vector) * velocity
        centripetal_force = np.array(vector_to_center) * 5.5 * velocity / self_center_distance

        return forward_force + centripetal_force

    def calculate_error_correction(self, partner_position, self_position, position_vector):
        # Maintain distance-to-center
        center = calculate_turn_center(position_vector, self.distance_lambda) # position_vector.position ?
        expected_distance_to_center = magnitude(difference_in_meters(position_vector.position, center))

        average_to_center = difference_in_meters(average(self_position, partner_position), center)

        center_correction = unitary(average_to_center) * np.array(expected_distance_to_center - magnitude(average_to_center))

        return center_correction

    def stop(self):
        self.navigate_subscription.dispose()
