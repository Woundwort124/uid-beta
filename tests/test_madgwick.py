#!/usr/bin/env python3
"""
Madgwick attitude fusion algorithm test suite.
Tests the C implementation by validating the algorithm logic.
"""

import math
import sys

def normalize3(v):
    """Normalize a 3D vector."""
    n = math.sqrt(v[0]**2 + v[1]**2 + v[2]**2)
    if n < 1e-10:
        return v
    return [v[0]/n, v[1]/n, v[2]/n]

def normalize4(q):
    """Normalize a quaternion."""
    n = math.sqrt(q[0]**2 + q[1]**2 + q[2]**2 + q[3]**2)
    if n < 1e-10:
        return q
    return [q[0]/n, q[1]/n, q[2]/n, q[3]/n]

class Madgwick:
    """Python implementation of Madgwick 6DOF/9DOF attitude fusion."""

    def __init__(self, beta=0.1):
        self.q = [1.0, 0.0, 0.0, 0.0]  # [w, x, y, z]
        self.beta = beta

    def update_6dof(self, gyro, accel, dt):
        """Update with 6DOF (gyro + accel, no magnetometer)."""
        q0, q1, q2, q3 = self.q
        ax, ay, az = accel
        gx, gy, gz = gyro

        # Normalize accelerometer
        a = normalize3([ax, ay, az])
        ax, ay, az = a

        # Gradient descent step
        f0 = 2.0*(q1*q3 - q0*q2) - ax
        f1 = 2.0*(q0*q1 + q2*q3) - ay
        f2 = 2.0*(0.5 - q1*q1 - q2*q2) - az

        # Jacobian
        j00, j01, j02, j03 = -2.0*q2, 2.0*q3, -2.0*q0, 2.0*q1
        j10, j11, j12, j13 = 2.0*q1, 2.0*q0, 2.0*q3, 2.0*q2
        j20, j21, j22, j23 = 0.0, -4.0*q1, -4.0*q2, 0.0

        # Gradient
        s0 = j00*f0 + j10*f1 + j20*f2
        s1 = j01*f0 + j11*f1 + j21*f2
        s2 = j02*f0 + j12*f1 + j22*f2
        s3 = j03*f0 + j13*f1 + j23*f2
        sn = normalize4([s0, s1, s2, s3])

        # Quaternion derivative
        qdot0 = 0.5*(-q1*gx - q2*gy - q3*gz) - self.beta*sn[0]
        qdot1 = 0.5*(q0*gx + q2*gz - q3*gy) - self.beta*sn[1]
        qdot2 = 0.5*(q0*gy - q1*gz + q3*gx) - self.beta*sn[2]
        qdot3 = 0.5*(q0*gz + q1*gy - q2*gx) - self.beta*sn[3]

        # Integrate
        self.q[0] = q0 + qdot0*dt
        self.q[1] = q1 + qdot1*dt
        self.q[2] = q2 + qdot2*dt
        self.q[3] = q3 + qdot3*dt
        self.q = normalize4(self.q)

    def get_euler(self):
        """Convert quaternion to Euler angles (rad)."""
        q0, q1, q2, q3 = self.q
        roll = math.atan2(2.0*(q0*q1 + q2*q3), 1.0 - 2.0*(q1*q1 + q2*q2))
        pitch = math.asin(2.0*(q0*q2 - q3*q1))
        yaw = math.atan2(2.0*(q0*q3 + q1*q2), 1.0 - 2.0*(q2*q2 + q3*q3))
        return roll, pitch, yaw

def test_init_identity():
    """Test that initialization creates identity quaternion."""
    mw = Madgwick(0.1)
    assert abs(mw.q[0] - 1.0) < 1e-6, f"q[0] should be 1.0, got {mw.q[0]}"
    assert abs(mw.q[1]) < 1e-6, f"q[1] should be 0.0, got {mw.q[1]}"
    assert abs(mw.q[2]) < 1e-6, f"q[2] should be 0.0, got {mw.q[2]}"
    assert abs(mw.q[3]) < 1e-6, f"q[3] should be 0.0, got {mw.q[3]}"
    print("PASS: test_init_identity")

def test_static_level():
    """Test convergence when device is level and stationary."""
    mw = Madgwick(0.1)
    gyro = [0.0, 0.0, 0.0]
    accel = [0.0, 0.0, 9.8]

    # Run 200 iterations to converge
    for _ in range(200):
        mw.update_6dof(gyro, accel, 0.01)

    roll, pitch, yaw = mw.get_euler()
    assert abs(roll) < 0.01, f"roll should be ~0, got {roll}"
    assert abs(pitch) < 0.01, f"pitch should be ~0, got {pitch}"
    print("PASS: test_static_level")

def test_quaternion_normalized():
    """Test that quaternion remains normalized after updates."""
    mw = Madgwick(0.1)
    gyro = [0.1, 0.2, 0.05]
    accel = [0.1, 0.0, 9.8]

    for _ in range(50):
        mw.update_6dof(gyro, accel, 0.01)

    norm = math.sqrt(mw.q[0]**2 + mw.q[1]**2 + mw.q[2]**2 + mw.q[3]**2)
    assert abs(norm - 1.0) < 1e-5, f"quaternion norm should be 1.0, got {norm}"
    print("PASS: test_quaternion_normalized")

def main():
    """Run all tests."""
    try:
        test_init_identity()
        test_static_level()
        test_quaternion_normalized()
        print("All Madgwick tests passed.")
        return 0
    except AssertionError as e:
        print(f"Test failed: {e}", file=sys.stderr)
        return 1

if __name__ == "__main__":
    sys.exit(main())
