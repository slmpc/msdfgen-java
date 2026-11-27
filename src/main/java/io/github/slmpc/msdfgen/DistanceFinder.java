package io.github.slmpc.msdfgen;

import java.util.List;

/** Selects signed perpendicular distances by channel and combines overlapping contours. */
final class DistanceFinder {
    private static final double DISTANCE_DELTA_FACTOR = 1.001;
    private final boolean multichannel;
    private final ContourSelector[] contours;
    private final Selector shape;
    private final Selector inner;
    private final Selector outer;
    private final Edge.Distance measured = new Edge.Distance();
    private final double[] roots = new double[3];
    private Vec2 previousPoint = Vec2.ZERO;

    DistanceFinder(Outline outline, boolean multichannel) {
        this.multichannel = multichannel;
        int channels = multichannel ? 3 : 1;
        List<List<Edge>> outlines = outline.contours();
        contours = new ContourSelector[outlines.size()];
        for (int i = 0; i < contours.length; i++) contours[i] = new ContourSelector(outlines.get(i), channels);
        shape = new Selector(channels);
        inner = new Selector(channels);
        outer = new Selector(channels);
    }

    double[] distance(Vec2 point) {
        double delta = DISTANCE_DELTA_FACTOR * point.subtract(previousPoint).length();
        previousPoint = point;
        for (ContourSelector contour : contours) {
            Selector selector = contour.selector;
            selector.reset(delta);
            for (EdgeCache cache : contour.edges) {
                int mask = multichannel ? cache.edge.color : 1;
                selector.visit(cache, mask, point, measured, roots);
            }
            selector.resolve(point);
        }
        if (contours.length == 1) return contours[0].selector.result;

        shape.clear();
        inner.clear();
        outer.clear();
        for (ContourSelector contour : contours) {
            Selector selector = contour.selector;
            shape.merge(selector);
            if (contour.winding > 0 && selector.scalar >= 0) inner.merge(selector);
            if (contour.winding < 0 && selector.scalar <= 0) outer.merge(selector);
        }
        shape.resolve(point);
        inner.resolve(point);
        outer.resolve(point);

        Selector selected;
        int winding;
        double limit;
        if (inner.scalar >= 0 && Math.abs(inner.scalar) <= Math.abs(outer.scalar)) {
            selected = inner;
            winding = 1;
            limit = Math.abs(outer.scalar);
        } else if (outer.scalar <= 0 && Math.abs(outer.scalar) < Math.abs(inner.scalar)) {
            selected = outer;
            winding = -1;
            limit = Math.abs(inner.scalar);
        } else {
            return shape.result;
        }

        for (ContourSelector contour : contours) {
            Selector candidate = contour.selector;
            if (contour.winding == winding && Math.abs(candidate.scalar) < limit
                    && winding * candidate.scalar > winding * selected.scalar) selected = candidate;
        }
        for (ContourSelector contour : contours) {
            Selector candidate = contour.selector;
            if (contour.winding != winding && candidate.scalar * selected.scalar >= 0
                    && Math.abs(candidate.scalar) < Math.abs(selected.scalar)) selected = candidate;
        }
        return selected.scalar == shape.scalar ? shape.result : selected.result;
    }

    private static final class ContourSelector {
        final int winding;
        final Selector selector;
        final EdgeCache[] edges;

        ContourSelector(List<Edge> outline, int channels) {
            winding = Outline.winding(outline);
            selector = new Selector(channels);
            int count = outline.size();
            edges = new EdgeCache[count];
            for (int i = 0; i < count; i++) {
                Edge previous = outline.get((i + count - 2) % count);
                Edge current = outline.get((i + count - 1) % count);
                Edge next = outline.get(i);
                edges[i] = new EdgeCache(previous, current, next);
            }
        }
    }

    private static final class Selector {
        final Channel[] channels;
        final double[] result;
        double scalar;

        Selector(int channelCount) {
            channels = new Channel[channelCount];
            result = new double[channelCount];
            for (int i = 0; i < channelCount; i++) channels[i] = new Channel();
        }

        void clear() {
            for (Channel channel : channels) channel.clear();
        }

        void reset(double delta) {
            for (Channel channel : channels) channel.reset(delta);
        }

        void visit(EdgeCache cache, int mask, Vec2 point, Edge.Distance measured, double[] roots) {
            double delta = DISTANCE_DELTA_FACTOR * point.subtract(cache.point).length();
            for (int c = 0; c < channels.length; c++) {
                if ((mask & (1 << c)) != 0 && channels[c].isRelevant(cache, delta)) {
                    measure(cache, mask, point, measured, roots);
                    return;
                }
            }
        }

        private void measure(EdgeCache cache, int mask, Vec2 point, Edge.Distance measured, double[] roots) {
            Edge edge = cache.edge;
            edge.signedDistance(point, measured, roots);
            Vec2 fromStart = point.subtract(edge.start);
            Vec2 fromEnd = point.subtract(edge.end);
            cache.point = point;
            cache.absDistance = Math.abs(measured.value);
            cache.startDomain = fromStart.dot(cache.startDomainDirection);
            cache.endDomain = -fromEnd.dot(cache.endDomainDirection);

            double startPerpendicular = fromStart.cross(cache.startDirection);
            double endPerpendicular = fromEnd.cross(cache.endDirection);
            boolean useStart = cache.startDomain > 0 && fromStart.dot(cache.startDirection) < 0
                    && Math.abs(startPerpendicular) < cache.absDistance;
            boolean useEnd = cache.endDomain > 0 && fromEnd.dot(cache.endDirection) > 0
                    && Math.abs(endPerpendicular) < cache.absDistance;
            if (cache.startDomain > 0) cache.startPerpendicular = useStart ? startPerpendicular : measured.value;
            if (cache.endDomain > 0) cache.endPerpendicular = useEnd ? endPerpendicular : measured.value;

            for (int c = 0; c < channels.length; c++) {
                if ((mask & (1 << c)) == 0) continue;
                Channel channel = channels[c];
                if (channel.isCloser(measured.value, measured.alignment)) {
                    channel.set(edge, measured.value, measured.alignment, measured.parameter);
                }
                if (useStart) channel.addPerpendicular(startPerpendicular);
                if (useEnd) channel.addPerpendicular(endPerpendicular);
            }
        }

        void merge(Selector other) {
            for (int i = 0; i < channels.length; i++) channels[i].merge(other.channels[i]);
        }

        void resolve(Vec2 point) {
            for (int i = 0; i < channels.length; i++) result[i] = channels[i].distance(point);
            scalar = channels.length == 1 ? result[0] : Msdf.median(result[0], result[1], result[2]);
        }
    }

    private static final class EdgeCache {
        final Edge edge;
        final Vec2 startDirection;
        final Vec2 endDirection;
        final Vec2 startDomainDirection;
        final Vec2 endDomainDirection;
        Vec2 point = Vec2.ZERO;
        double absDistance;
        double startDomain;
        double endDomain;
        double startPerpendicular;
        double endPerpendicular;

        EdgeCache(Edge previous, Edge edge, Edge next) {
            this.edge = edge;
            startDirection = edge.startDirection.unit(true);
            endDirection = edge.endDirection.unit(true);
            startDomainDirection = previous.endDirection.unit(true).add(startDirection).unit(true);
            endDomainDirection = endDirection.add(next.startDirection.unit(true)).unit(true);
        }
    }

    private static final class Channel {
        private double trueDistance;
        private double alignment;
        private double parameter;
        private Edge nearest;
        private double negative;
        private double positive;

        Channel() {
            clear();
        }

        void clear() {
            trueDistance = -Double.MAX_VALUE;
            alignment = 0;
            reset(0);
        }

        void reset(double delta) {
            trueDistance += Edge.signed(delta, trueDistance);
            negative = -Math.abs(trueDistance);
            positive = Math.abs(trueDistance);
            nearest = null;
            parameter = 0;
        }

        boolean isRelevant(EdgeCache cache, double delta) {
            return cache.absDistance - delta <= Math.abs(trueDistance)
                    || Math.abs(cache.startDomain) < delta || Math.abs(cache.endDomain) < delta
                    || (cache.startDomain > 0 && canImprove(cache.startPerpendicular, delta))
                    || (cache.endDomain > 0 && canImprove(cache.endPerpendicular, delta));
        }

        private boolean canImprove(double distance, double delta) {
            return distance < 0 ? distance + delta >= negative : distance - delta <= positive;
        }

        boolean isCloser(double distance, double dot) {
            return Math.abs(distance) < Math.abs(trueDistance)
                    || (Math.abs(distance) == Math.abs(trueDistance) && dot < alignment);
        }

        void set(Edge edge, double distance, double dot, double t) {
            nearest = edge;
            trueDistance = distance;
            alignment = dot;
            parameter = t;
        }

        void addPerpendicular(double distance) {
            if (distance <= 0 && distance > negative) negative = distance;
            if (distance >= 0 && distance < positive) positive = distance;
        }

        void merge(Channel other) {
            if (isCloser(other.trueDistance, other.alignment)) {
                set(other.nearest, other.trueDistance, other.alignment, other.parameter);
            }
            negative = Math.max(negative, other.negative);
            positive = Math.min(positive, other.positive);
        }

        double distance(Vec2 point) {
            double result = trueDistance < 0 ? negative : positive;
            if (nearest == null) return result;
            double perpendicular = trueDistance;
            if (parameter < 0) {
                Vec2 offset = point.subtract(nearest.start);
                if (offset.dot(nearest.startUnit) < 0) perpendicular = offset.cross(nearest.startUnit);
            } else if (parameter > 1) {
                Vec2 offset = point.subtract(nearest.end);
                if (offset.dot(nearest.endUnit) > 0) perpendicular = offset.cross(nearest.endUnit);
            }
            if (Math.abs(perpendicular) <= Math.abs(trueDistance) && Math.abs(perpendicular) < Math.abs(result)) {
                result = perpendicular;
            }
            return result;
        }
    }
}
