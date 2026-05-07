"""
Mock Data - Generate mock BEV perception data for testing.
"""

import random
from dataclasses import dataclass
from typing import List, Optional


@dataclass
class MockPaintedPoint:
    """Mock BEV object for testing without ROS."""
    id: int
    classification_label: str
    confidence: float
    x: float
    y: float
    z: float
    length: float
    width: float
    height: float
    yaw: float
    velocity_x: float
    velocity_y: float


@dataclass
class MockPointPaintingOutput:
    """Mock BEV perception output for testing without ROS."""
    objects: List[MockPaintedPoint]
    performance_mode: str
    header_timestamp_sec: int = 0
    header_timestamp_nanosec: int = 0


class MockDataGenerator:
    """Generator for mock BEV perception data."""

    CLASSIFICATIONS = ['car', 'truck', 'bus', 'pedestrian', 'bicycle', 'unknown']

    def __init__(self, seed: Optional[int] = None):
        if seed is not None:
            random.seed(seed)

    def generate_object(self, obj_id: int) -> MockPaintedPoint:
        """Generate a single mock BEV object."""
        classification = random.choice(self.CLASSIFICATIONS)
        confidence = random.uniform(0.5, 1.0)

        # Position within 50m radius
        angle = random.uniform(0, 2 * 3.14159)
        distance = random.uniform(5, 45)
        x = distance * 3.14159 * 0 / 180  # Simplified
        x = distance * (2 * random.random() - 1)
        y = distance * (2 * random.random() - 1)
        z = 0.0

        # Size based on classification
        if classification == 'car':
            length = random.uniform(3.5, 5.0)
            width = random.uniform(1.6, 2.0)
            height = random.uniform(1.4, 1.8)
        elif classification == 'truck':
            length = random.uniform(6.0, 12.0)
            width = random.uniform(2.2, 2.6)
            height = random.uniform(2.5, 4.0)
        elif classification == 'bus':
            length = random.uniform(8.0, 12.0)
            width = random.uniform(2.4, 2.8)
            height = random.uniform(3.0, 3.5)
        elif classification == 'pedestrian':
            length = random.uniform(0.4, 0.6)
            width = random.uniform(0.4, 0.6)
            height = random.uniform(1.5, 1.9)
        elif classification == 'bicycle':
            length = random.uniform(1.5, 2.0)
            width = random.uniform(0.5, 0.7)
            height = random.uniform(1.0, 1.5)
        else:
            length = random.uniform(1.0, 5.0)
            width = random.uniform(0.5, 2.5)
            height = random.uniform(0.5, 3.0)

        yaw = random.uniform(-3.14159, 3.14159)
        speed = random.uniform(0, 20)
        velocity_x = speed * (2 * random.random() - 1)
        velocity_y = speed * (2 * random.random() - 1)

        return MockPaintedPoint(
            id=obj_id,
            classification_label=classification,
            confidence=confidence,
            x=x,
            y=y,
            z=z,
            length=length,
            width=width,
            height=height,
            yaw=yaw,
            velocity_x=velocity_x,
            velocity_y=velocity_y
        )

    def generate_output(
        self,
        num_objects: int = 10,
        performance_mode: str = 'balanced'
    ) -> MockPointPaintingOutput:
        """Generate a mock BEV perception output."""
        objects = [self.generate_object(i + 1) for i in range(num_objects)]
        return MockPointPaintingOutput(
            objects=objects,
            performance_mode=performance_mode
        )


# Convenience functions
_generator = MockDataGenerator(seed=42)


def generate_mock_objects(num: int = 10) -> List[MockPaintedPoint]:
    """Generate mock BEV objects."""
    return _generator.generate_output(num).objects


def generate_mock_output(
    num_objects: int = 10,
    mode: str = 'balanced'
) -> MockPointPaintingOutput:
    """Generate mock BEV perception output."""
    return _generator.generate_output(num_objects, mode)
