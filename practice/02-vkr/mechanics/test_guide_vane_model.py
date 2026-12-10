"""Модульные проверки кинематической модели направляющего аппарата."""
import unittest

from guide_vane_model import (
    ActuatorGeometry,
    VaneLinkage,
    ReferenceGuideVaneGeometry,
    actuator_force,
    generalized_ring_torque,
)


class ActuatorGeometryTests(unittest.TestCase):
    def setUp(self):
        self.geometry = ActuatorGeometry(
            ring_center=(0.0, 0.0),
            ring_attachment_radius=0.8,
            ring_attachment_angle=0.0,
            fixed_anchor=(1.2, -0.5),
        )

    def test_ds_dphi_matches_finite_difference(self):
        phi = 0.17
        h = 1e-6
        numeric = (
            self.geometry.length(phi + h) - self.geometry.length(phi - h)
        ) / (2.0 * h)
        analytic = self.geometry.ds_dphi(phi)
        self.assertAlmostEqual(analytic, numeric, places=7)

    def test_stroke_is_zero_at_reference_angle(self):
        self.assertAlmostEqual(self.geometry.stroke(0.1, 0.1), 0.0, places=12)


class ReferenceGuideVaneGeometryTests(unittest.TestCase):
    def setUp(self):
        # Условные размеры только для проверки вычислительных формул статьи.
        self.geometry = ReferenceGuideVaneGeometry(
            D0=1.6, Dc=1.0, l_lever=0.15, l_link=0.5, D_servo=1.2
        )

    def test_ring_angle_and_link_angles_close(self):
        delta = 0.4
        phi = self.geometry.ring_angle_from_lever(delta)
        gamma, beta = self.geometry.link_angles(phi, delta)
        self.assertTrue(0.0 < gamma < 3.141592653589793)
        self.assertTrue(-3.141592653589793 <= beta <= 3.141592653589793)

    def test_servo_stroke_is_zero_at_initial_position(self):
        self.assertAlmostEqual(self.geometry.servo_stroke(0.0, 0.5), 0.0, places=12)

    def test_kinematic_coefficient_is_finite_and_positive(self):
        delta = 0.4
        phi = self.geometry.ring_angle_from_lever(delta)
        value = self.geometry.kinematic_coefficient(phi, delta, vane_count=12)
        self.assertGreater(value, 0.0)

    def test_coefficient_scales_linearly_with_vane_count(self):
        delta = 0.4
        phi = self.geometry.ring_angle_from_lever(delta)
        k12 = self.geometry.kinematic_coefficient(phi, delta, vane_count=12)
        k6 = self.geometry.kinematic_coefficient(phi, delta, vane_count=6)
        self.assertAlmostEqual(k12, 2.0 * k6, places=12)

    def test_servo_stroke_derivative_matches_finite_difference(self):
        phi = 0.20
        phi_m = 0.60
        h = 1e-6
        numeric = (
            self.geometry.servo_stroke(phi + h, phi_m)
            - self.geometry.servo_stroke(phi - h, phi_m)
        ) / (2.0 * h)
        analytic = self.geometry.d_stroke_d_ring_angle(phi, phi_m)
        self.assertAlmostEqual(analytic, numeric, places=8)

    def test_stroke_between_lever_positions_is_nonnegative(self):
        stroke = self.geometry.servo_stroke_between(
            delta=0.4, delta_closed=0.2, phi_m=0.60
        )
        self.assertGreaterEqual(stroke, 0.0)
        self.assertLess(stroke, self.geometry.D_servo * 0.5)


class VaneLinkageTests(unittest.TestCase):
    def setUp(self):
        self.linkage = VaneLinkage(
            vane_axis=(1.0, 0.0),
            crank_radius=0.1,
            crank_offset=0.0,
            ring_center=(0.0, 0.0),
            ring_pin_radius=0.8,
            ring_pin_offset=0.0,
            connecting_rod_length=0.3,
        )

    def test_link_length_closure_and_derivative(self):
        phi = 0.02
        psi = self.linkage.solve_vane_angle(phi, 0.05)
        self.assertAlmostEqual(self.linkage.residual(phi, psi), 0.0, places=9)

        h = 1e-6
        psi_plus = self.linkage.solve_vane_angle(phi + h, psi)
        psi_minus = self.linkage.solve_vane_angle(phi - h, psi)
        numeric = (psi_plus - psi_minus) / (2.0 * h)
        analytic = self.linkage.dpsi_dphi(phi, psi)
        self.assertAlmostEqual(analytic, numeric, places=5)


class VirtualWorkTests(unittest.TestCase):
    def test_generalized_ring_torque(self):
        value = generalized_ring_torque(
            vane_moments=(10.0, -4.0),
            dpsi_dphi=(2.0, 0.5),
            ring_friction_torque=1.0,
        )
        self.assertAlmostEqual(value, 19.0, places=12)

    def test_actuator_force(self):
        force = actuator_force(
            ring_load_torque=100.0,
            ds_dphi=0.25,
            efficiency=0.8,
        )
        self.assertAlmostEqual(force, -500.0, places=12)


if __name__ == "__main__":
    unittest.main()
