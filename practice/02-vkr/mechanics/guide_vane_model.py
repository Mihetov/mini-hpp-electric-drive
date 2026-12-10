#!/usr/bin/env python3
"""Параметрическая кинематическая модель направляющего аппарата.

Геометрия вводится отдельными параметрами. В файле нет встроенных размеров
проектируемой мини-ГЭС. Демонстрационные данные в __main__ служат только
проверке вычислительного ядра и не являются исходными данными ВКР.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from math import acos, atan2, cos, sin, hypot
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
class ReferenceGuideVaneGeometry:
    """Расчётная схема по Вениосову и соавторам (2021), рис. 3–4.

    Эта модель относится к геометрии статьи и не является обязательным
    конструктивным решением RU 2702312 C2. Использовать её численно можно
    только после проверки соответствия принятой компоновки рисункам статьи.

    D0 — диаметр направляющего аппарата, м;
    Dc — диаметр расположения серёг на регулирующем кольце, м;
    l_lever — длина накладки/рычага, м;
    l_link — длина серьги, м;
    D_servo — диаметр расположения точки крепления тяги сервомотора, м.
    """

    D0: float
    Dc: float
    l_lever: float
    l_link: float
    D_servo: float

    def point_a(self, delta: float) -> Point:
        return (
            self.l_lever * sin(delta),
            self.l_lever * cos(delta),
        )

    def point_b(self, phi: float) -> Point:
        return (
            self.D0 / 2.0 - self.Dc / 2.0 * cos(phi),
            self.Dc / 2.0 * sin(phi),
        )

    def ring_angle_from_lever(self, delta: float) -> float:
        """Угол кольца φ = ε − ω по геометрической схеме статьи."""
        x_a, y_a = self.point_a(delta)
        dx = self.D0 / 2.0 - x_a
        radius = hypot(y_a, dx)
        if radius <= 1e-12 or self.Dc <= 0.0:
            raise ValueError("Недопустимая геометрия направляющего аппарата.")
        cos_omega = (
            radius**2 + (self.Dc / 2.0)**2 - self.l_link**2
        ) / (radius * self.Dc)
        if not -1.0 <= cos_omega <= 1.0:
            raise ValueError(
                "Геометрическая цепь не замыкается: проверьте D0, Dc, "
                "длины накладки/серьги и угол delta."
            )
        epsilon = atan2(y_a, dx)
        omega = acos(cos_omega)
        return epsilon - omega

    def link_angles(self, phi: float, delta: float) -> tuple[float, float]:
        """Возвращает (gamma, beta) по определениям статьи."""
        x_a, y_a = self.point_a(delta)
        x_b, y_b = self.point_b(phi)
        cos_gamma = (
            self.l_lever**2 + self.l_link**2 - (x_b**2 + y_b**2)
        ) / (2.0 * self.l_lever * self.l_link)
        if not -1.0 <= cos_gamma <= 1.0:
            raise ValueError(
                "Геометрическая цепь не замыкается для заданных phi и delta."
            )
        gamma = acos(cos_gamma)
        beta = phi - atan2(x_a - x_b, y_a - y_b)
        return gamma, beta

    def servo_stroke(self, phi: float, phi_m: float) -> float:
        """Ход штока S по проекции дуги на хорду согласно рис. 4 статьи.

        Применять только для кинематической схемы, соответствующей рис. 4.
        Для другого крепления исполнительной тяги использовать ActuatorGeometry.
        """
        return self.D_servo * sin(phi / 2.0) * cos(phi_m / 2.0 - phi / 2.0)

    def kinematic_coefficient(
        self, phi: float, delta: float, vane_count: int
    ) -> float:
        """Коэффициент k по формуле статьи для заданного положения."""
        if vane_count <= 0:
            raise ValueError("Число направляющих лопаток должно быть положительным.")
        gamma, beta = self.link_angles(phi, delta)
        denominator = self.l_lever * self.D_servo * sin(gamma)
        if abs(denominator) <= 1e-12:
            raise ValueError("Кинематическая сингулярность: sin(gamma) близок к нулю.")
        return vane_count * self.Dc * cos(beta) / denominator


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


@dataclass(frozen=True)
class GuideVaneKinematicState:
    """Состояние по аналитической методике Вениосова и соавторов."""

    lever_angle_rad: float
    ring_angle_rad: float
    gamma_rad: float
    beta_rad: float
    x_a_m: float
    y_a_m: float
    x_b_m: float
    y_b_m: float
    epsilon_rad: float
    omega_rad: float
    kinematic_coefficient: float


@dataclass(frozen=True)
class GuideVaneArticleModel:
    """Кинематика направляющего аппарата по формулам статьи 2021 года.

    D0 — диаметр направляющего аппарата, м;
    Dc — диаметр расположения серёг на регулирующем кольце, м;
    l_h — длина накладки (рычага), м;
    l_c — длина серьги, м;
    d_us — диаметр расположения шарниров тяги сервопривода, м;
    phi_m — центральный угол полного хода тяги сервопривода, рад;
    z0 — число направляющих лопаток.

    Это не размеры, взятые из патента RU 2702312 C2. Геометрия статьи
    является отдельной расчётной методикой и должна быть адаптирована
    под собственную компоновку ВКР.
    """

    d0: float
    dc: float
    l_h: float
    l_c: float
    d_us: float
    phi_m: float
    z0: int

    def __post_init__(self) -> None:
        for name in ("d0", "dc", "l_h", "l_c", "d_us", "phi_m"):
            value = getattr(self, name)
            if value <= 0.0:
                raise ValueError(f"{name} должен быть положительным.")
        if not isinstance(self.z0, int) or isinstance(self.z0, bool) or self.z0 <= 0:
            raise ValueError("z0 должно быть положительным целым числом.")
        if self.phi_m >= 2.0 * 3.141592653589793:
            raise ValueError("phi_m должен быть меньше полного оборота.")

    @staticmethod
    def _checked_acos(value: float, name: str) -> float:
        # Допуск предназначен только для округления на границе [-1; 1].
        if value < -1.0 - 1e-10 or value > 1.0 + 1e-10:
            raise ValueError(
                f"Геометрия не замыкается: аргумент arccos для {name} "
                f"вне диапазона [-1; 1] ({value:.9g})."
            )
        value = max(-1.0, min(1.0, value))
        return math.acos(value)

    def state(self, delta: float) -> GuideVaneKinematicState:
        """Рассчитать phi, gamma, beta и кинематический коэффициент для delta.

        delta — угол положения накладки, рад. Положительное направление
        кольца должно быть согласовано с принятой в расчёте ориентацией.
        """
        x_a = self.l_h * math.sin(delta)
        y_a = self.l_h * math.cos(delta)
        x_axis = self.d0 / 2.0 - x_a
        radial = math.hypot(y_a, x_axis)
        if radial <= 1e-12:
            raise ValueError("Вырожденная геометрия точки A.")

        # Статья: epsilon = atan(y_A / (D0/2 - x_A)).
        # atan2 сохраняет корректный квадрант.
        epsilon = math.atan2(y_a, x_axis)

        # Статья: omega = acos((rho^2 + (Dc/2)^2 - lc^2) / (rho*Dc)).
        omega_argument = (
            radial * radial + (self.dc / 2.0) ** 2 - self.l_c**2
        ) / (radial * self.dc)
        omega = self._checked_acos(omega_argument, "omega")
        phi = epsilon - omega

        x_b = self.d0 / 2.0 - self.dc / 2.0 * math.cos(phi)
        y_b = self.dc / 2.0 * math.sin(phi)

        gamma_argument = (
            self.l_h**2 + self.l_c**2 - (x_b * x_b + y_b * y_b)
        ) / (2.0 * self.l_h * self.l_c)
        gamma = self._checked_acos(gamma_argument, "gamma")

        # Статья использует arctan((x_A-x_B)/(y_A-y_B)).
        # atan2 обеспечивает определённую ветвь при смене знака знаменателя.
        beta = phi - math.atan2(x_a - x_b, y_a - y_b)

        if abs(math.sin(gamma)) <= 1e-12:
            raise ValueError("Сингулярное положение: sin(gamma) близок к нулю.")

        kinematic_coefficient = (
            self.z0 * self.dc * math.cos(beta)
            / (self.l_h * self.d_us * math.sin(gamma))
        )
        return GuideVaneKinematicState(
            lever_angle_rad=delta,
            ring_angle_rad=phi,
            gamma_rad=gamma,
            beta_rad=beta,
            x_a_m=x_a,
            y_a_m=y_a,
            x_b_m=x_b,
            y_b_m=y_b,
            epsilon_rad=epsilon,
            omega_rad=omega,
            kinematic_coefficient=kinematic_coefficient,
        )

    def servo_stroke(self, ring_travel_angle: float) -> float:
        """Ход штока по формуле статьи, м.

        ring_travel_angle — модуль углового хода кольца от закрытого положения.
        Полный диапазон ограничен phi_m — центральным углом между крайними
        положениями сервомоторной тяги.
        """
        if ring_travel_angle < -1e-12:
            raise ValueError("Угол хода должен быть неотрицательным.")
        if ring_travel_angle > self.phi_m + 1e-10:
            raise ValueError("Угол хода превышает заданный полный угол phi_m.")
        phi_bar = max(0.0, min(self.phi_m, ring_travel_angle))
        return (
            self.d_us
            * math.sin(phi_bar / 2.0)
            * math.cos(self.phi_m / 2.0 - phi_bar / 2.0)
        )

    def d_stroke_d_ring_angle(self, ring_travel_angle: float) -> float:
        """Аналитическая производная хода штока по углу кольца, м/рад."""
        if not 0.0 <= ring_travel_angle <= self.phi_m:
            raise ValueError("Угол находится вне диапазона [0; phi_m].")
        return 0.5 * self.d_us * math.cos(
            ring_travel_angle - self.phi_m / 2.0
        )

    def state_sweep(
        self, lever_angles: Iterable[float]
    ) -> list[GuideVaneKinematicState]:
        """Рассчитать таблицу угловых состояний накладки и кольца."""
        return [self.state(delta) for delta in lever_angles]

    def actuator_stroke_from_lever(
        self, delta: float, delta_closed: float
    ) -> float:
        """Ход исполнительной тяги от состояния закрытия до delta."""
        phi = self.state(delta).ring_angle_rad
        phi_closed = self.state(delta_closed).ring_angle_rad
        return self.servo_stroke(abs(phi - phi_closed))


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
