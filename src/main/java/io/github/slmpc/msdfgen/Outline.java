package io.github.slmpc.msdfgen;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;

/** Prepares copies of the input contours using msdfgen's normalization and simple coloring. */
final class Outline {
    private static final double SCANLINE_RATIO = .5 * (Math.sqrt(5) - 1);
    private static final double CONVERGENCE_THRESHOLD = .000001 - 1;
    private static final double DISPLACEMENT = (10.0 / 9)
            * Math.sqrt(1 - CONVERGENCE_THRESHOLD * CONVERGENCE_THRESHOLD) / CONVERGENCE_THRESHOLD;

    private final List<List<Edge>> contours = new ArrayList<>();
    private int color = 6; // Seed zero starts with cyan and always rotates by one channel.

    Outline(Shape shape) {
        this(shape, false);
    }

    Outline(Shape shape, boolean preserveOrientation) {
        for (Shape.Contour contour : shape.contours) {
            if (contour.edges.isEmpty()) continue;
            List<Edge> edges = new ArrayList<>(contour.edges);
            Vec2 previous = edges.get(edges.size() - 1).end;
            for (Edge edge : edges) {
                if (!previous.sameAs(edge.start)) {
                    throw new IllegalArgumentException("Contour edges must form a closed chain");
                }
                previous = edge.end;
            }
            normalize(edges);
            contours.add(edges);
        }

        // TrueType uses nonzero winding for overlapping fills. Forcing nested contours to
        // alternate would turn an overlapping inner fill into a hole.
        if (!preserveOrientation) orientContours();
        for (List<Edge> edges : contours) colorEdges(edges);
    }

    List<List<Edge>> contours() {
        return contours;
    }

    private static void normalize(List<Edge> edges) {
        int count = edges.size();
        if (count == 1) {
            List<Edge> thirds = edges.get(0).thirds();
            edges.clear();
            edges.addAll(thirds);
            return;
        }
        for (int i = 0; i < count; i++) {
            int previous = (i + count - 1) % count;
            Edge incoming = edges.get(previous);
            Edge outgoing = edges.get(i);
            if (incoming.endUnit.dot(outgoing.startUnit) < CONVERGENCE_THRESHOLD) {
                Vec2 axis = outgoing.startUnit.subtract(incoming.endUnit).unit(false).multiply(DISPLACEMENT);
                if (curveOrdering(incoming, outgoing) < 0) axis = axis.multiply(-1);
                edges.set(previous, incoming.deconverge(true, axis.orthogonal(true)));
                edges.set(i, outgoing.deconverge(false, axis.orthogonal(false)));
            }
        }
    }

    // The first nonzero cross-product coefficient determines the order of the curves at a cusp.
    private static int curveOrdering(Edge incoming, Edge outgoing) {
        Vec2[] a = coefficients(incoming.reverse());
        Vec2[] b = coefficients(outgoing);
        Vec2 a1 = a[0], a2 = a[1], a3 = a[2];
        Vec2 b1 = b[0], b2 = b[1], b3 = b[2];
        if (!a1.sameAs(Vec2.ZERO) && !b1.sameAs(Vec2.ZERO)) {
            double aLength = a1.length();
            double bLength = b1.length();
            return firstSign(
                    aLength * a1.cross(b2) + bLength * a2.cross(b1),
                    aLength * aLength * a1.cross(b3) + aLength * bLength * a2.cross(b2) + bLength * bLength * a3.cross(b1),
                    aLength * a2.cross(b3) + bLength * a3.cross(b2),
                    a3.cross(b3));
        }
        if (!b1.sameAs(Vec2.ZERO)) return degenerateOrdering(a, b);
        if (!a1.sameAs(Vec2.ZERO)) return -degenerateOrdering(b, a);
        return firstSign(Math.sqrt(a2.length()) * a2.cross(b3) + Math.sqrt(b2.length()) * a3.cross(b2), a3.cross(b3));
    }

    private static int degenerateOrdering(Vec2[] a, Vec2[] b) {
        return firstSign(a[2].cross(b[0]), a[1].cross(b[1]), a[2].cross(b[1]), a[1].cross(b[2]), a[2].cross(b[2]));
    }

    private static int firstSign(double... coefficients) {
        for (double value : coefficients) {
            if (value != 0) return (int) Math.signum(value);
        }
        return 0;
    }

    private static Vec2[] coefficients(Edge edge) {
        Vec2[] points = edge.points;
        Vec2 first = points[1].subtract(points[0]);
        if (edge.degree == 1 || (edge.degree == 2 && (points[1].sameAs(edge.start) || points[1].sameAs(edge.end)))
                || (edge.degree == 3 && (points[1].sameAs(edge.start) || points[1].sameAs(edge.end))
                && (points[2].sameAs(edge.start) || points[2].sameAs(edge.end)))) {
            return new Vec2[]{edge.end.subtract(edge.start), Vec2.ZERO, Vec2.ZERO};
        }
        Vec2 second = points[2].subtract(points[1]).subtract(first);
        if (edge.degree == 2) return new Vec2[]{first.multiply(2), second, Vec2.ZERO};
        Vec2 third = points[3].subtract(points[2]).subtract(points[2].subtract(points[1])).subtract(second);
        return new Vec2[]{first.multiply(3), second.multiply(3), third};
    }

    private void orientContours() {
        int[] orientations = new int[contours.size()];
        List<Intersection> intersections = new ArrayList<>();
        double[] x = new double[3];
        int[] directions = new int[3];
        double[] roots = new double[3];
        for (int i = 0; i < contours.size(); i++) {
            if (orientations[i] != 0) continue;
            double y = scanlineY(contours.get(i));
            for (int j = 0; j < contours.size(); j++) {
                for (Edge edge : contours.get(j)) {
                    int count = edge.intersections(y, x, directions, roots);
                    for (int k = 0; k < count; k++) intersections.add(new Intersection(x[k], directions[k], j));
                }
            }
            intersections.sort(Comparator.comparingDouble(Intersection::x));
            for (int j = 0; j < intersections.size(); j++) {
                Intersection current = intersections.get(j);
                if ((j > 0 && current.x == intersections.get(j - 1).x)
                        || (j + 1 < intersections.size() && current.x == intersections.get(j + 1).x)) continue;
                orientations[current.contour] += 2 * ((j & 1) ^ (current.direction > 0 ? 1 : 0)) - 1;
            }
            intersections.clear();
        }
        for (int i = 0; i < orientations.length; i++) {
            if (orientations[i] >= 0) continue;
            List<Edge> edges = contours.get(i);
            List<Edge> reversed = new ArrayList<>(edges.size());
            for (int j = edges.size() - 1; j >= 0; j--) reversed.add(edges.get(j).reverse());
            contours.set(i, reversed);
        }
    }

    private static double scanlineY(List<Edge> edges) {
        double start = edges.get(0).start.y();
        for (Edge edge : edges) {
            if (edge.end.y() != start) return (1 - SCANLINE_RATIO) * start + SCANLINE_RATIO * edge.end.y();
        }
        for (Edge edge : edges) {
            double y = edge.point(SCANLINE_RATIO).y();
            if (y != start) return (1 - SCANLINE_RATIO) * start + SCANLINE_RATIO * y;
        }
        return start;
    }

    private void colorEdges(List<Edge> edges) {
        double crossThreshold = Math.sin(3.0);
        List<Integer> corners = new ArrayList<>();
        Vec2 previousDirection = edges.get(edges.size() - 1).endUnit;
        for (int i = 0; i < edges.size(); i++) {
            Edge edge = edges.get(i);
            if (previousDirection.dot(edge.startUnit) <= 0
                    || Math.abs(previousDirection.cross(edge.startUnit)) > crossThreshold) {
                corners.add(i);
            }
            previousDirection = edge.endUnit;
        }
        switchColor(0);
        if (corners.isEmpty()) {
            edges.replaceAll(edge -> edge.withColor(color));
            return;
        }
        int start = corners.get(0);
        int count = edges.size();
        if (corners.size() == 1) {
            int[] colors = {color, Edge.WHITE, switchColor(0)};
            if (count >= 3) {
                for (int i = 0; i < count; i++) {
                    int index = (start + i) % count;
                    edges.set(index, edges.get(index).withColor(colors[(3 * i + 1) / count]));
                }
            } else {
                List<Edge> split = new ArrayList<>(3 * count);
                for (int i = 0; i < count; i++) split.addAll(edges.get((start + i) % count).thirds());
                int groupSize = split.size() / 3;
                edges.clear();
                for (int i = 0; i < split.size(); i++) edges.add(split.get(i).withColor(colors[i / groupSize]));
            }
            return;
        }
        int firstColor = color;
        int nextCorner = 1;
        for (int i = 0; i < count; i++) {
            int index = (start + i) % count;
            if (nextCorner < corners.size() && corners.get(nextCorner) == index) {
                switchColor(++nextCorner == corners.size() ? firstColor : 0);
            }
            edges.set(index, edges.get(index).withColor(color));
        }
    }

    private int switchColor(int banned) {
        int common = color & banned;
        int shifted = color << 1;
        color = Integer.bitCount(common) == 1 ? common ^ Edge.WHITE : (shifted | (shifted >> 3)) & Edge.WHITE;
        return color;
    }

    static int winding(List<Edge> edges) {
        double area = 0;
        Vec2 previous = edges.get(edges.size() - 1).point(edges.size() == 2 ? .5 : 0);
        for (Edge edge : edges) {
            area += shoelace(previous, edge.start);
            previous = edge.start;
            if (edges.size() == 2) {
                previous = edge.point(.5);
                area += shoelace(edge.start, previous);
            }
        }
        return (int) Math.signum(area);
    }

    private static double shoelace(Vec2 a, Vec2 b) {
        return (b.x() - a.x()) * (a.y() + b.y());
    }

    private record Intersection(double x, int direction, int contour) {}
}
