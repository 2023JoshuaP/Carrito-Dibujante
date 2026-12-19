// Direccion "arriba" en los ejes de la IMU, medida con el acelerometro en reposo.
// Permite obtener el giro del carro aunque el modulo este inclinado, de canto o invertido.
#pragma once
#include <math.h>

struct Vertical {
    float ux = 0, uy = 0, uz = 1;

    // Aceleracion cruda a +-2 g (16384 = 1 g). Devuelve false si no parece gravedad.
    bool medir(float ax, float ay, float az) {
        const float n = sqrt(ax * ax + ay * ay + az * az);
        if (n < 0.7f * 16384 || n > 1.3f * 16384) return false;
        ux = ax / n; uy = ay / n; uz = az / n;
        return true;
    }
    float giro(float gx, float gy, float gz) const { return gx * ux + gy * uy + gz * uz; }
    float inclinacion() const { return acos(uz > 1 ? 1 : (uz < -1 ? -1 : uz)) * 57.29578f; }
};
