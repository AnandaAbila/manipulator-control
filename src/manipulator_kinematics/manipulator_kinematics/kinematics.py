from dataclasses import dataclass
import math
from typing import Dict, Optional, Tuple
import yaml


@dataclass
class ArmDimensions:
    """Physical link dimensions (meters) and joint angle limits (radians)."""
    d1: float
    l2: float
    l3: float
    l4: float
    joint_limits: Optional[Dict[str, Tuple[float, float]]] = None

    def __post_init__(self) -> None:
        if self.joint_limits is None:
            # Conservative safe angle limits estimated from SolidWorks CAD assembly
            self.joint_limits = {
                'joint_1': (math.radians(-135.0), math.radians(135.0)),
                'joint_2': (math.radians(-100.0), math.radians(45.0)),
                'joint_3': (math.radians(-110.0), math.radians(110.0)),
                'joint_4': (math.radians(-90.0), math.radians(90.0)),
            }

    @classmethod
    def from_yaml(cls, yaml_path: str) -> 'ArmDimensions':
        """Load link lengths from the shared arm_dimensions.yaml file."""
        with open(yaml_path, 'r', encoding='utf-8') as file:
            data = yaml.safe_load(file)['arm_dimensions']
        return cls(
            d1=float(data['d1']),
            l2=float(data['l2']),
            l3=float(data['l3']),
            l4=float(data['l4']),
        )


@dataclass
class JointCommand:
    """Solved joint target in both radians (ROS/RViz2) and step pulses (STM32)."""
    angles_rad: Tuple[float, float, float, float]
    steps: Tuple[int, int, int, int]


class ManipulatorKinematics:
    """Analytical FK/IK solver and stepper pulse converter for the 4-DOF arm."""

    # 200 full steps/rev (1.8 deg NEMA 17) * 16 microsteps (A4988) = 3200 pulses/rev
    MOTOR_PULSES_PER_REV: int = 3200
    # J1 (1:1), J2 (4:1 planetary), J3 (4:1 planetary), J4 (1:1)
    GEAR_RATIOS: Tuple[float, float, float, float] = (1.0, 4.0, 4.0, 1.0)

    def __init__(self, dimensions: ArmDimensions) -> None:
        self.dims = dimensions
        self.pulses_per_rev: Tuple[float, ...] = tuple(
            self.MOTOR_PULSES_PER_REV * ratio for ratio in self.GEAR_RATIOS
        )

    def forward_kinematics(
        self, angles: Tuple[float, float, float, float]
    ) -> Tuple[float, float, float]:
        """Compute pointer tip (x, y, z) in meters from joint angles (rad)."""
        theta1, theta2, theta3, theta4 = angles

        # Cumulative pitch angles from horizontal (+X); positive pitch tilts downward (-Z)
        phi2 = theta2
        phi3 = theta2 + theta3
        phi4 = theta2 + theta3 + theta4

        # Radial reach in XY-plane and vertical height Z
        r = (
            self.dims.l2 * math.cos(phi2)
            + self.dims.l3 * math.cos(phi3)
            + self.dims.l4 * math.cos(phi4)
        )
        z = self.dims.d1 - (
            self.dims.l2 * math.sin(phi2)
            + self.dims.l3 * math.sin(phi3)
            + self.dims.l4 * math.sin(phi4)
        )

        x = r * math.cos(theta1)
        y = r * math.sin(theta1)
        return (x, y, z)

    def inverse_kinematics(
        self,
        x: float,
        y: float,
        z: float,
        pitch: float = math.pi / 2.0,
    ) -> Tuple[float, float, float, float]:
        """Solve (theta1, theta2, theta3, theta4) in radians for target (x, y, z).

        Default pitch = pi/2 rad (90 deg) points the straight rod vertically downward.
        """
        # 1. Base rotation (yaw) and horizontal radial distance
        theta1 = math.atan2(y, x)
        r = math.hypot(x, y)

        # 2. Wrist J4 position decoupled from pointer tip using L4 and desired pitch
        r_w = r - self.dims.l4 * math.cos(pitch)
        z_w = z + self.dims.l4 * math.sin(pitch)

        # 3. Distance from Shoulder J2 (at height d1) to Wrist J4
        dz = z_w - self.dims.d1
        y_down = -dz  # Positive downward to match URDF +Y right-hand rule
        d_sq = r_w**2 + y_down**2
        dist = math.sqrt(d_sq)

        # 4. Workspace reachability check
        l2 = self.dims.l2
        l3 = self.dims.l3
        max_reach = l2 + l3
        min_reach = abs(l2 - l3)
        if dist > max_reach or dist < min_reach:
            raise ValueError(
                f'Target ({x:.3f}, {y:.3f}, {z:.3f}) m is out of reachable workspace '
                f'(wrist distance {dist:.3f} m not in [{min_reach:.3f}, {max_reach:.3f}] m)'
            )

        # 5. Law of Cosines for Elbow J3 (elbow-up configuration: theta3 >= 0)
        cos_theta3 = (d_sq - l2**2 - l3**2) / (2.0 * l2 * l3)
        cos_theta3 = max(-1.0, min(1.0, cos_theta3))
        theta3 = math.acos(cos_theta3)

        # 6. Shoulder J2 and Wrist J4 angles
        k1 = l2 + l3 * math.cos(theta3)
        k2 = l3 * math.sin(theta3)
        theta2 = math.atan2(y_down, r_w) - math.atan2(k2, k1)
        theta4 = pitch - (theta2 + theta3)

        solved_angles = (theta1, theta2, theta3, theta4)
        self._validate_joint_limits(solved_angles)
        return solved_angles

    def angles_to_steps(
        self, angles: Tuple[float, float, float, float]
    ) -> Tuple[int, int, int, int]:
        """Convert joint angles (rad) to integer step counts for STM32."""
        step_list = []
        for theta, ppr in zip(angles, self.pulses_per_rev):
            pulses = int(round((theta / (2.0 * math.pi)) * ppr))
            step_list.append(pulses)
        return tuple(step_list)  # type: ignore[return-value]

    def compute_command(
        self,
        x: float,
        y: float,
        z: float,
        pitch: float = math.pi / 2.0,
    ) -> JointCommand:
        """Full pipeline helper: target (x, y, z) -> JointCommand (angles + steps)."""
        angles = self.inverse_kinematics(x, y, z, pitch=pitch)
        steps = self.angles_to_steps(angles)
        return JointCommand(angles_rad=angles, steps=steps)

    def _validate_joint_limits(
        self, angles: Tuple[float, float, float, float]
    ) -> None:
        """Raise ValueError if any joint angle exceeds physical URDF limits."""
        joint_names = ('joint_1', 'joint_2', 'joint_3', 'joint_4')
        for name, angle in zip(joint_names, angles):
            low, high = self.dims.joint_limits[name]  # type: ignore[index]
            if not (low <= angle <= high):
                raise ValueError(
                    f'{name} angle {math.degrees(angle):.2f} deg out of limits '
                    f'[{math.degrees(low):.2f}, {math.degrees(high):.2f}] deg'
                )