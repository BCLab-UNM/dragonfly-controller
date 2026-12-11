#!/usr/bin/env python3
import math
import time
import rx
import rx.operators as ops
import numpy as np

from geometry_msgs.msg import TwistStamped
from dragonfly_messages.msg import LatLon
from .ActionState import ActionState
from .Zigzag import Zigzag, DEFAULT_ANGLE_DEGREES, valid_angle_degrees

EARTH_CIRCUMFERENCE = 40008000

def createLatLon(latitude, longitude):
    return LatLon(latitude=latitude, longitude=longitude, relative_altitude=0.0)

def latlon_plus_meters(position, offset):
    longitude = position.longitude + ((offset[0]) / (math.cos(math.radians(position.latitude)) * (EARTH_CIRCUMFERENCE / 360)))
    latitude = position.latitude + ((offset[1]) / (EARTH_CIRCUMFERENCE / 360))
    return createLatLon(latitude, longitude)

def difference_in_meters(one, two):
    return [
        ((one.longitude - two.longitude) * (EARTH_CIRCUMFERENCE / 360) * math.cos(math.radians(one.latitude))),
        ((one.latitude - two.latitude) * (EARTH_CIRCUMFERENCE / 360))
    ]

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
    MAX_HORIZONTAL_SPEED = 3 # m/s, same limit as Sketch
    DEFAULT_LAMBDA = 0.1 # same fallback as Sketch

    def __init__(self, id, log_publisher, logger, local_setvelocity_publisher, distance_sqrt_lambda, lambda_value, drone_stream_factory, threshold, angle_degrees):
        self.log_publisher = log_publisher
        self.logger = logger
        self.local_setvelocity_publisher = local_setvelocity_publisher
        self.id = id
        self.drone_stream_factory = drone_stream_factory

        if not valid_angle_degrees(angle_degrees):
            self.logger.warn(f"{self.id}: Zigzag angle {angle_degrees} is not between 0 and 90 degrees, using {DEFAULT_ANGLE_DEGREES}")
            angle_degrees = DEFAULT_ANGLE_DEGREES

        if not (lambda_value > 0):
            self.logger.warn(f"{self.id}: Zigzag lambda_value {lambda_value} is not positive, using {self.DEFAULT_LAMBDA}")
            lambda_value = self.DEFAULT_LAMBDA

        self.zigzag_tracker = Zigzag(distance_sqrt_lambda, lambda_value, threshold, angle_degrees)
        self.origin = None
        self.start_time = None

        self.navigate_subscription = rx.empty().subscribe()

        self.started = False

        self.status = ActionState.WORKING

    def navigate(self, input):

        twist = TwistStamped()

        for vector in input:
            twist.twist.linear.x += vector[0] / 2
            twist.twist.linear.y += vector[1] / 2

        speed = math.hypot(twist.twist.linear.x, twist.twist.linear.y)
        if not math.isfinite(speed):
            self.logger.warn(f"{self.id}: Non-finite zigzag velocity, holding position", throttle_duration_sec=1.0)
            twist.twist.linear.x = 0.0
            twist.twist.linear.y = 0.0
        elif speed > self.MAX_HORIZONTAL_SPEED:
            twist.twist.linear.x *= self.MAX_HORIZONTAL_SPEED / speed
            twist.twist.linear.y *= self.MAX_HORIZONTAL_SPEED / speed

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
        if self.status == ActionState.WORKING:
            if self.origin is None:
                self.origin = position_reading
                self.start_time = time.monotonic()

            velocity = self.zigzag_tracker.update(difference_in_meters(position_reading, self.origin),
                                                  position_reading.value,
                                                  time.monotonic() - self.start_time)

            if self.zigzag_tracker.complete():
                self.end_zigzag()
            else:
                self.navigate([velocity])

    def end_zigzag(self):
        self.logger.info(f"{self.id}: End zigzag after {self.zigzag_tracker.travelled:.0f} m and {len(self.zigzag_tracker.crossings)} crossings")
        self.navigate([[0, 0]])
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

    def stop(self):
        self.navigate_subscription.dispose()
        self.navigate([[0, 0]])
