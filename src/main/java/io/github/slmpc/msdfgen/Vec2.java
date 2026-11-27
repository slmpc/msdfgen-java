package io.github.slmpc.msdfgen;

record Vec2(double x, double y) {
    static final Vec2 ZERO = new Vec2(0, 0);

    Vec2 add(Vec2 other) {
        return new Vec2(x + other.x, y + other.y);
    }

    Vec2 subtract(Vec2 other) {
        return new Vec2(x - other.x, y - other.y);
    }

    Vec2 multiply(double factor) {
        return new Vec2(x * factor, y * factor);
    }

    Vec2 mix(Vec2 other, double t) {
        return multiply(1 - t).add(other.multiply(t));
    }

    Vec2 orthogonal(boolean counterclockwise) {
        return counterclockwise ? new Vec2(-y, x) : new Vec2(y, -x);
    }

    double dot(Vec2 other) {
        return x * other.x + y * other.y;
    }

    double cross(Vec2 other) {
        return x * other.y - y * other.x;
    }

    double length() {
        return Math.sqrt(dot(this));
    }

    Vec2 unit(boolean allowZero) {
        double length = length();
        return length != 0 ? new Vec2(x / length, y / length) : allowZero ? ZERO : new Vec2(0, 1);
    }

    boolean sameAs(Vec2 other) {
        return x == other.x && y == other.y;
    }
}
