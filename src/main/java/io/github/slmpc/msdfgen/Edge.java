package io.github.slmpc.msdfgen;

import java.util.Arrays;
import java.util.List;

final class Edge {
    static final int WHITE = 7;
    private static final int CUBIC_SEARCH_STARTS = 4;
    private static final int CUBIC_SEARCH_STEPS = 4;

    final Vec2[] points;
    final int degree;
    final int color;
    final Vec2 start;
    final Vec2 end;
    final Vec2 startDirection;
    final Vec2 endDirection;
    final Vec2 startUnit;
    final Vec2 endUnit;

    private final Vec2 ab;
    private final Vec2 br;
    private final Vec2 as;

    Edge(int color, Vec2... points) {
        if (points.length == 3
                && (points[1].sameAs(points[0]) || points[1].sameAs(points[2]))) {
            // A quadratic whose control point coincides with either endpoint traces the same
            // straight segment with a nonlinear parameter. Keeping it quadratic makes the
            // cubic closest-point equation contain a zero root and can misclassify points far
            // beyond an endpoint as being inside the contour.
            points = new Vec2[]{points[0], points[2]};
        }
        this.points = points;
        this.degree = points.length - 1;
        this.color = color;
        start = points[0];
        end = points[degree];
        ab = points[1].subtract(start);
        br = degree >= 2 ? points[2].subtract(points[1]).subtract(ab) : Vec2.ZERO;
        as = degree == 3 ? points[3].subtract(points[2]).subtract(points[2].subtract(points[1])).subtract(br) : Vec2.ZERO;
        startDirection = endpointDirection(false);
        endDirection = endpointDirection(true);
        startUnit = startDirection.unit(false);
        endUnit = endDirection.unit(false);
    }

    private Vec2 endpointDirection(boolean atEnd) {
        int last = atEnd ? degree : 1;
        Vec2 direction = points[last].subtract(points[last - 1]);
        if (degree > 1 && direction.sameAs(Vec2.ZERO)) {
            return atEnd ? end.subtract(points[degree - 2]) : points[2].subtract(start);
        }
        return direction;
    }

    Vec2 point(double t) {
        if (t == 0) return start;
        if (t == 1) return end;
        if (degree == 1) return start.mix(end, t);
        Vec2 middle = points[1].mix(points[2], t);
        Vec2 left = start.mix(points[1], t).mix(middle, t);
        return degree == 2 ? left : left.mix(middle.mix(points[2].mix(end, t), t), t);
    }

    Edge reverse() {
        Vec2[] reversed = new Vec2[points.length];
        for (int i = 0; i < points.length; i++) reversed[i] = points[degree - i];
        return new Edge(color, reversed);
    }

    Edge withColor(int newColor) {
        return new Edge(newColor, points);
    }

    List<Edge> thirds() {
        double oneThird = 1.0 / 3;
        double twoThirds = 2.0 / 3;
        Vec2 first = point(oneThird);
        Vec2 second = point(twoThirds);
        if (degree == 1) {
            return List.of(new Edge(color, start, first), new Edge(color, first, second), new Edge(color, second, end));
        }
        Vec2 firstControl = start.mix(points[1], oneThird);
        Vec2 lastControl = points[degree - 1].mix(end, twoThirds);
        if (degree == 2) {
            Vec2 center = start.mix(points[1], 5.0 / 9).mix(points[1].mix(end, 4.0 / 9), .5);
            return List.of(new Edge(color, start, firstControl, first),
                    new Edge(color, first, center, second), new Edge(color, second, lastControl, end));
        }
        Vec2 middleFirst = points[1].mix(points[2], oneThird);
        Vec2 middleSecond = points[1].mix(points[2], twoThirds);
        Vec2 leftFirst = firstControl.mix(middleFirst, oneThird);
        Vec2 rightFirst = middleFirst.mix(points[2].mix(end, oneThird), oneThird);
        Vec2 leftSecond = start.mix(points[1], twoThirds).mix(middleSecond, twoThirds);
        Vec2 rightSecond = middleSecond.mix(lastControl, twoThirds);
        return List.of(new Edge(color, start, start.sameAs(points[1]) ? start : firstControl, leftFirst, first),
                new Edge(color, first, leftFirst.mix(rightFirst, twoThirds), leftSecond.mix(rightSecond, oneThird), second),
                new Edge(color, second, rightSecond, end.sameAs(points[2]) ? end : lastControl, end));
    }

    Edge deconverge(boolean atEnd, Vec2 displacement) {
        if (degree == 1) return this;
        Vec2[] cubic = degree == 2
                ? new Vec2[]{start, start.mix(points[1], 2.0 / 3), points[1].mix(end, 1.0 / 3), end}
                : points.clone();
        int index = atEnd ? 2 : 1;
        Vec2 endpoint = atEnd ? end : start;
        cubic[index] = cubic[index].add(displacement.multiply(cubic[index].subtract(endpoint).length()));
        return new Edge(color, cubic);
    }

    void signedDistance(Vec2 origin, Distance result, double[] roots) {
        Vec2 fromStart = start.subtract(origin);
        Vec2 fromEnd = end.subtract(origin);
        if (degree == 1) {
            double parameter = -fromStart.dot(ab) / ab.dot(ab);
            Vec2 endpoint = parameter > .5 ? fromEnd : fromStart;
            double endpointDistance = endpoint.length();
            if (parameter > 0 && parameter < 1) {
                double perpendicular = -fromStart.dot(startUnit.orthogonal(false));
                if (Math.abs(perpendicular) < endpointDistance) {
                    result.set(perpendicular, 0, parameter);
                    return;
                }
            }
            result.set(signed(endpointDistance, ab.cross(fromStart)),
                    Math.abs(startUnit.dot(endpoint.unit(false))), parameter);
            return;
        }

        double distance = signed(fromStart.length(), startDirection.cross(fromStart));
        double parameter = -fromStart.dot(startDirection) / startDirection.dot(startDirection);
        double endDistance = fromEnd.length();
        if (endDistance < Math.abs(distance)) {
            distance = signed(endDistance, endDirection.cross(fromEnd));
            parameter = degree == 2
                    ? origin.subtract(points[1]).dot(endDirection) / endDirection.dot(endDirection)
                    : endDirection.subtract(fromEnd).dot(endDirection) / endDirection.dot(endDirection);
        }
        if (degree == 2) {
            int count = Polynomial.cubic(roots, br.dot(br), 3 * ab.dot(br),
                    2 * ab.dot(ab) + fromStart.dot(br), fromStart.dot(ab));
            for (int i = 0; i < count; i++) {
                double t = roots[i];
                if (t > 0 && t < 1) {
                    Vec2 offset = fromStart.add(ab.multiply(2 * t)).add(br.multiply(t * t));
                    double length = offset.length();
                    if (length <= Math.abs(distance)) {
                        distance = signed(length, ab.add(br.multiply(t)).cross(offset));
                        parameter = t;
                    }
                }
            }
        } else {
            for (int i = 0; i <= CUBIC_SEARCH_STARTS; i++) {
                double t = (double) i / CUBIC_SEARCH_STARTS;
                Vec2 offset = cubicOffset(fromStart, t);
                Vec2 tangent = cubicTangent(t);
                double improved = improveCubicParameter(t, offset, tangent);
                if (!(improved > 0 && improved < 1)) continue;
                for (int step = 0; step < CUBIC_SEARCH_STEPS; step++) {
                    t = improved;
                    offset = cubicOffset(fromStart, t);
                    tangent = cubicTangent(t);
                    if (step + 1 == CUBIC_SEARCH_STEPS) break;
                    improved = improveCubicParameter(t, offset, tangent);
                    if (!(improved > 0 && improved < 1)) break;
                }
                double length = offset.length();
                if (length < Math.abs(distance)) {
                    distance = signed(length, tangent.cross(offset));
                    parameter = t;
                }
            }
        }
        double alignment = 0;
        if (!(parameter >= 0 && parameter <= 1)) {
            alignment = parameter < .5 ? Math.abs(startUnit.dot(fromStart.unit(false)))
                    : Math.abs(endUnit.dot(fromEnd.unit(false)));
        }
        result.set(distance, alignment, parameter);
    }

    private Vec2 cubicOffset(Vec2 fromStart, double t) {
        return fromStart.add(ab.multiply(3 * t)).add(br.multiply(3 * t * t)).add(as.multiply(t * t * t));
    }

    private Vec2 cubicTangent(double t) {
        return ab.multiply(3).add(br.multiply(6 * t)).add(as.multiply(3 * t * t));
    }

    private double improveCubicParameter(double t, Vec2 offset, Vec2 tangent) {
        Vec2 secondDerivative = br.multiply(6).add(as.multiply(6 * t));
        return t - offset.dot(tangent) / (tangent.dot(tangent) + offset.dot(secondDerivative));
    }

    static double signed(double magnitude, double sign) {
        return sign > 0 ? magnitude : -magnitude;
    }

    int intersections(double y, double[] x, int[] directions, double[] roots) {
        if (degree == 1) {
            if (!(y >= Math.min(start.y(), end.y()) && y < Math.max(start.y(), end.y()))) return 0;
            x[0] = point((y - start.y()) / (end.y() - start.y())).x();
            directions[0] = end.y() > start.y() ? 1 : -1;
            return 1;
        }
        int total = 0;
        int nextDirection = y > start.y() ? 1 : -1;
        x[0] = start.x();
        if (start.y() == y) {
            if (risesFromEndpoint(false)) directions[total++] = 1;
            else nextDirection = 1;
        }
        int count = degree == 2 ? Polynomial.quadratic(roots, br.y(), 2 * ab.y(), start.y() - y)
                : Polynomial.cubic(roots, as.y(), 3 * br.y(), 3 * ab.y(), start.y() - y);
        if (count > 1) Arrays.sort(roots, 0, count);
        for (int i = 0; i < count && total < degree; i++) {
            double t = roots[i];
            if (t >= 0 && t <= 1) {
                x[total] = degree == 2 ? start.x() + 2 * t * ab.x() + t * t * br.x()
                        : start.x() + 3 * t * ab.x() + 3 * t * t * br.x() + t * t * t * as.x();
                double tangent = degree == 2 ? ab.y() + t * br.y() : ab.y() + 2 * t * br.y() + t * t * as.y();
                if (nextDirection * tangent >= 0) {
                    directions[total++] = nextDirection;
                    nextDirection = -nextDirection;
                }
            }
        }
        if (end.y() == y) {
            if (nextDirection > 0 && total > 0) {
                total--;
                nextDirection = -1;
            }
            if (risesFromEndpoint(true) && total < degree) {
                x[total] = end.x();
                if (nextDirection < 0) {
                    directions[total++] = -1;
                    nextDirection = 1;
                }
            }
        }
        if (nextDirection != (y >= end.y() ? 1 : -1)) {
            if (total > 0) {
                total--;
            } else {
                if (Math.abs(end.y() - y) < Math.abs(start.y() - y)) x[0] = end.x();
                directions[total++] = nextDirection;
            }
        }
        return total;
    }

    private boolean risesFromEndpoint(boolean atEnd) {
        double y = atEnd ? end.y() : start.y();
        for (int i = 1; i <= degree; i++) {
            double controlY = points[atEnd ? degree - i : i].y();
            if (controlY != y) return controlY > y;
        }
        return false;
    }

    static final class Distance {
        double value;
        double alignment;
        double parameter;

        void set(double value, double alignment, double parameter) {
            this.value = value;
            this.alignment = alignment;
            this.parameter = parameter;
        }
    }
}
