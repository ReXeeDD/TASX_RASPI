import math
from typing import Tuple

from . import clamp_and_warn

def inverse_kinematics_2d(
    height: float,
    l1: float = 0.25,  # Hip to knee length (m)
    l2: float = 0.27,  # Knee to wheel center length (m)
    min_height: float = 0.25,
    reverse_crouch: bool = False,
) -> Tuple[float, float]:
    """Compute hip and knee angles for a desired height with asymmetric links.

    Args:
        height: Desired height of the hip above the ground [m].
        l1: Length of the upper leg / thigh [m].
        l2: Length of the lower leg / calf [m].
        min_height: Minimum allowed height to prevent instability [m].
        reverse_crouch: If True, bend knees backward (reverse crouch).

    Returns:
        Tuple of (hip_angle, knee_angle) in radians.
    """
    leg_length = l1 + l2

    # 1. Clamp height to safe physical limits
    safe_height = clamp_and_warn(
        height, lower=min_height, upper=leg_length, label="IK height"
    )
    
    # Ensure height is mathematically valid for the triangle
    if safe_height > leg_length:
        safe_height = leg_length
    if safe_height < abs(l1 - l2):
        safe_height = abs(l1 - l2)

    # 2. Use Law of Cosines to find the interior angles
    # Knee interior angle (alpha)
    cos_alpha = (l1**2 + l2**2 - safe_height**2) / (2 * l1 * l2)
    cos_alpha = max(-1.0, min(1.0, cos_alpha)) # Clamp to avoid float precision errors
    alpha = math.acos(cos_alpha)

    # Hip interior angle (beta)
    cos_beta = (l1**2 + safe_height**2 - l2**2) / (2 * l1 * safe_height)
    cos_beta = max(-1.0, min(1.0, cos_beta))
    beta = math.acos(cos_beta)

    # 3. Convert interior angles to robot joint angles
    # Hip angle is exactly the interior angle beta (0 = vertical)
    q_hip = beta
    
    # Knee angle is the deviation from a perfectly straight leg
    q_knee = -(math.pi - alpha)

    if reverse_crouch:
        # Reverse crouch: Thigh swings backward, knee bends forward
        q_hip = -q_hip
        q_knee = -q_knee

    return q_hip, q_knee

def calculate_pitch_offset(
    height: float,
    l1: float = 0.25,
    l2: float = 0.27,
    reverse_crouch: bool = True,
) -> float:
    """Calculate the pitch offset using empirically tuned balance multipliers."""
    
    # Masses from your XML / specs
    m_base = 2.126
    m_hip = 0.444   
    m_knee = 0.642  
    
    # 1. Look up the empirical multiplier for the current height
    # Format: (Height, Multiplier)
    tuning_data = [
        (0.25, 1.20),
        (0.28, 1.24),
        (0.30, 1.27),
        (0.32, 1.30),
        (0.34, 1.34),
        (0.36, 1.38),
        (0.38, 1.42),
        (0.40, 1.46),
        (0.42, 1.49),
        (0.44, 1.52),
        (0.46, 1.55),
        (0.48, 1.58),
        (0.50, 1.59),
        (0.51, 1.60),
        (0.52, 1.0)
    ]
        
    # Linear interpolation to find the exact multiplier
    balance_multiplier = 1.0
    if height <= tuning_data[0][0]:
        balance_multiplier = tuning_data[0][1]
    elif height >= tuning_data[-1][0]:
        balance_multiplier = tuning_data[-1][1]
    else:
        for i in range(len(tuning_data) - 1):
            h1, m1 = tuning_data[i]
            h2, m2 = tuning_data[i+1]
            if h1 <= height <= h2:
                # Interpolate between the two closest known data points
                t = (height - h1) / (h2 - h1)
                balance_multiplier = m1 + t * (m2 - m1)
                break

    # 2. Get the exact joint angles
    q_hip, _ = inverse_kinematics_2d(height, l1, l2, reverse_crouch=reverse_crouch)
    
    # 3. Calculate the shifted knee X position using the dynamic multiplier
    x_knee = l1 * math.sin(q_hip)
    x_knee_effective = x_knee * balance_multiplier 
    
    # 4. Calculate Vertical Heights (Z above ground)
    z_base = height + 0.03
    z_hip = height
    z_knee = height - (l1 * math.cos(q_hip))
    
    # 5. Center of Mass Moment Balance
    numerator = 2 * (m_knee * x_knee_effective)
    denominator = (m_base * z_base) + 2 * (m_hip * z_hip) + 2 * (m_knee * z_knee)
    
    pitch_offset = -numerator / denominator
    
    return pitch_offset
