package io.github.slmpc.msdfgen;

import java.util.ArrayList;
import java.util.List;

/** An outline in Cartesian coordinates, with Y increasing upwards. */
public final class Shape {
    final List<Contour> contours = new ArrayList<>();

    /** Adds a contour whose edges must connect in order and end at the starting point. */
    public Contour addContour() {
        Contour contour = new Contour();
        contours.add(contour);
        return contour;
    }

    /** A closed sequence of line and Bézier segments that belong to one outline. */
    public static final class Contour {
        final List<Edge> edges = new ArrayList<>();

        private Contour() {}

        public void line(double x0, double y0, double x1, double y1) {
            Vec2 start = point(x0, y0);
            Vec2 end = point(x1, y1);
            if (!start.sameAs(end)) edges.add(new Edge(Edge.WHITE, start, end));
        }

        public void quadratic(double x0, double y0, double cx, double cy, double x1, double y1) {
            Vec2 start = point(x0, y0);
            Vec2 control = point(cx, cy);
            Vec2 end = point(x1, y1);
            if (!start.sameAs(control) || !start.sameAs(end)) {
                edges.add(new Edge(Edge.WHITE, start, control, end));
            }
        }

        public void cubic(double x0, double y0, double cx0, double cy0, double cx1, double cy1, double x1, double y1) {
            Vec2 start = point(x0, y0);
            Vec2 control0 = point(cx0, cy0);
            Vec2 control1 = point(cx1, cy1);
            Vec2 end = point(x1, y1);
            if (!start.sameAs(control0) || !start.sameAs(control1) || !start.sameAs(end)) {
                edges.add(new Edge(Edge.WHITE, start, control0, control1, end));
            }
        }

        private static Vec2 point(double x, double y) {
            if (!Double.isFinite(x) || !Double.isFinite(y)) {
                throw new IllegalArgumentException("Outline coordinates must be finite");
            }
            return new Vec2(x, y);
        }
    }
}
