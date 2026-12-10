#!/usr/bin/env python3
"""Параметрическая кинематическая модель направляющего аппарата.

Геометрия вводится отдельными параметрами. В файле нет встроенных размеров
проектируемой мини-ГЭС. Демонстрационные данные в __main__ служат только
проверке вычислительного ядра и не являются исходными данными ВКР.
"""
from __future__ import annotations

from dataclasses import dataclass
from math import cos, sin, hypot
from typing import Iterable, Sequence

Point = tuple[float, float]


def sub(a: Point, b: Point) -> Point:
    return (a[0] - b[0], a[1] - b[1])


def dot(a: Point, b: Point) -> float:
    return a[0] * b[0] + a[1] * b[1]


def norm(a: Point) -> float:
    return hypot(a[0], a[1])


@dataclass(frozen=True)
class ActuatorGeometry:
    """Плоская геометрия линейного привода, действующего на кольцо.

    ring_center — центр вращения кольца, м;
    ring_attachment_radius — радиус точки крепления тяги, м;
    ring_attachment_angle — угловая координата крепления в исходном положении, рад;
    fixed_anchor — неподвижная точка крепления корпуса привода, м.
    """

    ring_center: Point
    ring_attachment_radius: float
    ring_attachment_angle: float
    fixed_anchor: Point

    def attachment(self, phi: float) -> Point:
        a = phi + self.ring_attachment_angle
        return (
            self.ring_center[0] + self.ring_attachment_radius * cos(a),
            self.ring_center[1] + self.ring_attachment_radius * sin(a),
        )

    def attachment_derivative(self, phi: float) -> Point:
        a = phi + self.ring_attachment_angle
        r = self.ring_attachment_radius
        return (-r * sin(a), r * cos(a))

    def length(self, phi: float) -> float:
        return norm(sub(self.attachment(phi), self.fixed_anchor))

    def ds_dphi(self, phi: float) -> float:
        """Подписанное ds/dφ, м/рад; знак задаёт направление перемещения."""
        delta = sub(self.attachment(phi), self.fixed_anchor)
        length = norm(delta)
        if length <= 1e-12:
            raise ValueError("Нулевая длина привода: проверьте координаты креплений.")
        return dot(delta, self.attachment_derivative(phi)) / length

    def stroke(self, phi: float, phi_closed: float) -> float:
        return self.length(phi) - self.length(phi_closed)


@dataclass(frozen=True)
class VaneLinkage:
    """Одна кинематическая ветвь «кривошип лопатки — серьга — кольцо».

    vane_axis — неподвижная ось лопатки, м;
    crank_radius — радиус пальца накладки, м;
    crank_offset — угловой сдвиг кривошипа относительно угла лопатки, рад;
    ring_center — центр кольца, м;
    ring_pin_radius — радиус пальца серьги на кольце, м;
    ring_pin_offset — угловой сдвиг пальца на кольце, рад;
    connecting_rod_length — длина серьги, м.
    """

    vane_axis: Point
    crank_radius: float
    crank_offset: float
    ring_center: Point
    ring_pin_radius: float
    ring_pin_offset: float
    connecting_rod_length: float

    def vane_pin(self, psi: float) -> Point:
        a = psi + self.crank_offset
        return (
            self.vane_axis[0] + self.crank_radius * cos(a),
            self.vane_axis[1] + self.crank_radius * sin(a),
        )

    def vane_pin_derivative(self, psi: float) -> Point:
        a = psi + self.crank_offset
        return (-self.crank_radius * sin(a), self.crank_radius * cos(a))

    def ring_pin(self, phi: float) -> Point:
        a = phi + self.ring_pin_offset
        return (
            self.ring_center[0] + self.ring_pin_radius * cos(a),
            self.ring_center[1] + self.ring_pin_radius * sin(a),
        )

    def ring_pin_derivative(self, phi: float) -> Point:
        a = phi + self.ring_pin_offset
        return (-self.ring_pin_radius * sin(a), self.ring_pin_radius * cos(a))

    def residual(self, phi: float, psi: float) -> float:
        delta = sub(self.vane_pin(psi), self.ring_pin(phi))
        return dot(delta, delta) - self.connecting_rod_length**2

    def solve_vane_angle(
        self,
        phi: float,
        initial_psi: float,
        tolerance: float = 1e-11,
        max_iterations: int = 80,
    ) -> float:
        """Решает условие постоянной длины серьги методом Ньютона.

        Начальное приближение рекомендуется брать из предыдущего шага по
        углу кольца: это сохраняет выбранную ветвь геометрического решения.
        """
        psi = initial_psi
        for _ in range(max_iterations):
            delta = sub(self.vane_pin(psi), self.ring_pin(phi))
            f = dot(delta, delta) - self.connecting_rod_length**2
            if abs(f) <= tolerance * max(1.0, self.connecting_rod_length**2):
                return psi
            derivative = 2.0 * dot(delta, self.vane_pin_derivative(psi))
            if abs(derivative) <= 1e-13:
                raise ValueError(
                    "Сингулярное положение: производная уравнения замыкания "
                    "по углу лопатки близка к нулю."
                )
            step = f / derivative
            if abs(step) > 0.5:
                step = 0.5 if step > 0.0 else -0.5
            psi -= step
        raise RuntimeError(
            "Не найдено положение лопатки; проверьте геометрию и начальное приближение."
        )

    def dpsi_dphi(self, phi: float, psi: float) -> float:
        """dψ/dφ из дифференцированного условия постоянной длины серьги."""
        delta = sub(self.vane_pin(psi), self.ring_pin(phi))
        numerator = dot(delta, self.ring_pin_derivative(phi))
        denominator = dot(delta, self.vane_pin_derivative(psi))
        if abs(denominator) <= 1e-13:
            raise ValueError("Сингулярное положение кинематической ветви.")
        return numerator / denominator


def generalized_ring_torque(
    vane_moments: Sequence[float],
    dpsi_dphi: Sequence[float],
    ring_friction_torque: float = 0.0,
    inertia_torque: float = 0.0,
) -> float:
    """Внешний обобщённый момент нагрузки кольца по принципу виртуальных работ.

    vane_moments[i] — момент гидравлической нагрузки и трения на i-й лопатке,
    Н·м; dpsi_dphi[i] = dψ_i/dφ. Знаки должны соответствовать одной системе
    положительных направлений. Момент привода должен компенсировать этот момент.
    """
    if len(vane_moments) != len(dpsi_dphi):
        raise ValueError("Число моментов и кинематических отношений не совпадает.")
    return (
        sum(m * k for m, k in zip(vane_moments, dpsi_dphi))
        + ring_friction_torque
        + inertia_torque
    )


def actuator_force(
    ring_load_torque: float,
    ds_dphi: float,
    efficiency: float,
) -> float:
    """Подписанная сила привода, компенсирующая внешний момент нагрузки кольца.

    Равновесие обобщённых сил: M_load + η·F_act·ds/dφ = 0.
    """
    if not 0.0 < efficiency <= 1.0:
        raise ValueError("КПД должен находиться в интервале (0; 1].")
    if abs(ds_dphi) <= 1e-12:
        raise ValueError("Мёртвая точка привода: ds/dφ близко к нулю.")
    return -ring_load_torque / (efficiency * ds_dphi)


def actuator_sweep(
    geometry: ActuatorGeometry,
    phi_closed: float,
    ring_angles: Iterable[float],
) -> list[dict[str, float]]:
    """Расчёт длины, хода и эффективного плеча привода по углу кольца."""
    rows: list[dict[str, float]] = []
    for phi in ring_angles:
        derivative = geometry.ds_dphi(phi)
        rows.append(
            {
                "ring_angle_rad": phi,
                "actuator_length_m": geometry.length(phi),
                "rod_stroke_m": geometry.stroke(phi, phi_closed),
                "ds_dphi_m_per_rad": derivative,
                "effective_arm_m": abs(derivative),
            }
        )
    return rows


if __name__ == "__main__":
    # Условная геометрия только для проверки вычислительного ядра.
    # Эти размеры НЕ являются параметрами ВКР.
    test_geometry = ActuatorGeometry(
        ring_center=(0.0, 0.0),
        ring_attachment_radius=0.8,
        ring_attachment_angle=0.0,
        fixed_anchor=(1.2, -0.5),
    )
    for result in actuator_sweep(test_geometry, 0.0, (0.0, 0.1, 0.2)):
        print(result)
