# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu
"""Classes bound to geometric-path and reference-generator grammar rules."""

from __future__ import annotations

from motion_spec_dsl.classes.coordinates import const_value


class Figure8Spec:
    """A figure-eight centred on `anchor`'s position, lobes along its in-plane rotation."""

    def __init__(self, parent, anchor, radius, plane_normal, form) -> None:
        self.parent = parent
        self.anchor = anchor
        self.radius = radius
        self.plane_normal = plane_normal
        self.form = form


class PathValue:
    def __init__(self, parent, lerp, circle, arc, helix, figure8) -> None:
        self.parent = parent
        self.lerp = lerp
        self.circle = circle
        self.arc = arc
        self.helix = helix
        self.figure8 = figure8


class ProfileSpec:
    """Authored limits and shape for an online velocity profile."""

    def __init__(
        self, parent, max_velocity, max_acceleration, measured_velocity, max_jerk, shape
    ) -> None:
        self.parent = parent
        self.max_velocity = max_velocity
        self.max_acceleration = max_acceleration
        self.measured_velocity = measured_velocity
        self.max_jerk = max_jerk
        self.shape = shape


class AdmittanceSpec:
    """A mass-damper-spring yield to a measured force axis, `force` a view onto it.

    `max-excursion` bounds how far the yield travels from where the motion started: a limit, not
    a spring, so letting go leaves the arm where it is. `deadband` is the force that counts as
    none, subtracted from the magnitude so the force stays continuous as a push crosses it.
    """

    def __init__(
        self,
        parent,
        force,
        mass,
        damping,
        stiffness,
        max_velocity,
        max_velocity_unit,
        max_excursion,
        max_excursion_unit,
        deadband,
        deadband_unit,
        release_threshold,
        release_threshold_unit,
    ) -> None:
        self.parent = parent
        self.force = force
        self.mass = const_value(mass)
        self.damping = const_value(damping)
        self.stiffness = const_value(stiffness)
        self.max_velocity = const_value(max_velocity)
        self.max_velocity_unit = max_velocity_unit
        # zero: unbounded excursion, deadband off
        self.max_excursion = const_value(max_excursion) if max_excursion else 0.0
        self.max_excursion_unit = max_excursion_unit
        self.deadband = const_value(deadband) if deadband else 0.0
        self.deadband_unit = deadband_unit
        self.release_threshold = (
            const_value(release_threshold) if release_threshold else self.deadband
        )
        # magnitudes: a negative one is a mistake, not a sign to drop
        negative = [
            name
            for name, value in (
                ("max-excursion", self.max_excursion),
                ("deadband", self.deadband),
                ("release-threshold", self.release_threshold),
            )
            if value < 0.0
        ]
        if negative:
            raise ValueError(f"admittance {', '.join(negative)} must not be negative")
        self.release_threshold_unit = release_threshold_unit
        if self.release_threshold > self.deadband:
            raise ValueError(
                f"admittance release-threshold {self.release_threshold} must not exceed "
                f"deadband {self.deadband} -- the yield would never release"
            )
