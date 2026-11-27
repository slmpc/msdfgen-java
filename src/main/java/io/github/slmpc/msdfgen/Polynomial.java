package io.github.slmpc.msdfgen;

final class Polynomial {
    private Polynomial() {}

    static int quadratic(double[] roots, double a, double b, double c) {
        if (a == 0 || Math.abs(b) > 1e12 * Math.abs(a)) {
            if (b == 0) {
                return c == 0 ? -1 : 0;
            }
            roots[0] = -c / b;
            return 1;
        }
        double discriminant = b * b - 4 * a * c;
        if (discriminant > 0) {
            double sqrt = Math.sqrt(discriminant);
            roots[0] = (-b + sqrt) / (2 * a);
            roots[1] = (-b - sqrt) / (2 * a);
            return 2;
        }
        if (discriminant == 0) {
            roots[0] = -b / (2 * a);
            return 1;
        }
        return 0;
    }

    static int cubic(double[] roots, double a, double b, double c, double d) {
        if (a == 0 || Math.abs(b / a) >= 1e6) {
            return quadratic(roots, b, c, d);
        }
        double normalizedB = b / a;
        double normalizedB2 = normalizedB * normalizedB;
        double normalizedC = c / a;
        double q = (1.0 / 9) * (normalizedB2 - 3 * normalizedC);
        double r = (1.0 / 54) * (normalizedB * (2 * normalizedB2 - 9 * normalizedC) + 27 * (d / a));
        double r2 = r * r;
        double q3 = q * q * q;
        double shift = normalizedB * (1.0 / 3);
        if (r2 < q3) {
            double t = Math.acos(Math.max(-1, Math.min(1, r / Math.sqrt(q3))));
            double magnitude = -2 * Math.sqrt(q);
            roots[0] = magnitude * Math.cos(t / 3) - shift;
            roots[1] = magnitude * Math.cos((t + 2 * Math.PI) / 3) - shift;
            roots[2] = magnitude * Math.cos((t - 2 * Math.PI) / 3) - shift;
            return 3;
        }
        double u = (r < 0 ? 1 : -1) * Math.pow(Math.abs(r) + Math.sqrt(r2 - q3), 1.0 / 3);
        double v = u == 0 ? 0 : q / u;
        roots[0] = u + v - shift;
        if (u == v || Math.abs(u - v) < 1e-12 * Math.abs(u + v)) {
            roots[1] = -.5 * (u + v) - shift;
            return 2;
        }
        return 1;
    }
}
