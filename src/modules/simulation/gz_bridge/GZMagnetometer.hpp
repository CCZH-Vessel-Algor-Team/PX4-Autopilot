// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <matrix/matrix/math.hpp>

inline matrix::Vector3f gzMagnetometerToFrdGauss(const matrix::Vector3f &field, bool si_flu)
{
	if (si_flu) {
		return 1e4f * matrix::Vector3f(field(0), -field(1), -field(2));
	}

	// Preserve the existing Harmonic NED/Gauss bridge for other worlds.
	return matrix::Vector3f(-field(1), -field(0), field(2));
}
