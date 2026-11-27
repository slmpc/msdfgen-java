package io.github.slmpc.msdfgen;

import java.util.List;

/** Implements the default edge-priority correction from msdfgen. */
final class ErrorCorrection {
    private static final int PROTECTED = 1;
    private static final int ERROR = 2;
    private static final int CANDIDATE = 1;
    private static final int ARTIFACT = 2;
    private static final double PROTECTION_TOLERANCE = 1.001;
    private static final double DEVIATION_RATIO = 10.0 / 9;
    private static final double IMPROVEMENT_RATIO = 10.0 / 9;
    private static final double ARTIFACT_EPSILON = .01;
    private static final int[] DX = {-1, 0, 1, 0, -1, 1, -1, 1};
    private static final int[] DY = {0, -1, 0, 1, -1, -1, 1, 1};

    private final float[] pixels;
    private final int width;
    private final int height;
    private final Msdf.Transform transform;
    private final byte[] stencil;
    private final double[] spans = new double[DX.length];
    private final float[] radii = new float[DX.length];
    private final float[] linear = new float[3];
    private final float[] quadratic = new float[3];
    private final double[] extrema = new double[3];
    private final double[] roots = new double[2];
    private final float[] interpolated = new float[3];
    private final float[] corrected = new float[3];

    ErrorCorrection(float[] pixels, int width, int height, Msdf.Transform transform) {
        this.pixels = pixels;
        this.width = width;
        this.height = height;
        this.transform = transform;
        stencil = new byte[width * height];
        for (int i = 0; i < DX.length; i++) {
            double x = DX[i] * transform.distanceScale() / transform.scaleX();
            double y = DY[i] * transform.distanceScale() / transform.scaleY();
            double span = Math.sqrt(x * x + y * y);
            spans[i] = DEVIATION_RATIO * span;
            radii[i] = (float) (PROTECTION_TOLERANCE * span);
        }
    }

    void correct(Outline outline) {
        protectCorners(outline);
        protectEdges();
        findErrors(null);
        for (int i = 0; i < stencil.length; i++) stencil[i] |= PROTECTED;
        findErrors(new DistanceFinder(outline, false));
        for (int i = 0; i < stencil.length; i++) {
            if ((stencil[i] & ERROR) == 0) continue;
            int index = 3 * i;
            float median = medianAt(index);
            pixels[index] = median;
            pixels[index + 1] = median;
            pixels[index + 2] = median;
        }
    }

    private void protectCorners(Outline outline) {
        for (List<Edge> contour : outline.contours()) {
            Edge previous = contour.get(contour.size() - 1);
            for (Edge edge : contour) {
                if (Integer.bitCount(previous.color & edge.color) <= 1) {
                    int left = (int) Math.floor(transform.scaleX() * (edge.start.x() + transform.translateX()) - .5);
                    int bottom = (int) Math.floor(transform.scaleY() * (edge.start.y() + transform.translateY()) - .5);
                    for (int y = Math.max(0, bottom); y <= bottom + 1 && y < height; y++) {
                        for (int x = Math.max(0, left); x <= left + 1 && x < width; x++) {
                            stencil[y * width + x] |= PROTECTED;
                        }
                    }
                }
                previous = edge;
            }
        }
    }

    private void protectEdges() {
        for (int y = 0; y < height; y++) {
            for (int x = 0; x < width; x++) {
                int pixel = y * width + x;
                if (x + 1 < width) protectPair(pixel, pixel + 1, radii[2]);
                if (y + 1 < height) {
                    protectPair(pixel, pixel + width, radii[3]);
                    if (x > 0) protectPair(pixel, pixel + width - 1, radii[6]);
                    if (x + 1 < width) protectPair(pixel, pixel + width + 1, radii[7]);
                }
            }
        }
    }

    private void protectPair(int first, int second, float radius) {
        int a = 3 * first;
        int b = 3 * second;
        float am = medianAt(a);
        float bm = medianAt(b);
        if (!(Math.abs(am - .5f) + Math.abs(bm - .5f) < radius)) return;

        for (int c = 0; c < 3; c++) {
            double t = (pixels[a + c] - .5) / (pixels[a + c] - pixels[b + c]);
            if (t > 0 && t < 1) {
                float red = mix(pixels[a], pixels[b], t);
                float green = mix(pixels[a + 1], pixels[b + 1], t);
                float blue = mix(pixels[a + 2], pixels[b + 2], t);
                if (Msdf.median(red, green, blue) == mix(pixels[a + c], pixels[b + c], t)) {
                    if (pixels[a + c] != am) stencil[first] |= PROTECTED;
                    if (pixels[b + c] != bm) stencil[second] |= PROTECTED;
                }
            }
        }
    }

    private void findErrors(DistanceFinder finder) {
        for (int y = 0; y < height; y++) {
            int step = finder != null && (y & 1) != 0 ? -1 : 1;
            int x = step == 1 ? 0 : width - 1;
            for (int column = 0; column < width; column++, x += step) {
                int center = y * width + x;
                if ((stencil[center] & ERROR) != 0) continue;
                int a = 3 * center;
                float am = medianAt(a);
                boolean protectedPixel = (stencil[center] & PROTECTED) != 0;
                for (int i = 0; i < DX.length; i++) {
                    int nx = x + DX[i];
                    int ny = y + DY[i];
                    if (nx < 0 || nx >= width || ny < 0 || ny >= height) continue;
                    int neighbor = 3 * (ny * width + nx);
                    float bm = medianAt(neighbor);
                    // Attribute the artifact to the texel farther from the edge.
                    if (!(Math.abs(am - .5f) >= Math.abs(bm - .5f))) continue;
                    boolean hasArtifact = i < 4
                            ? linearArtifact(a, neighbor, am, bm, spans[i], protectedPixel, x, y, i, finder)
                            : diagonalArtifact(a, 3 * (y * width + nx), 3 * (ny * width + x), neighbor,
                                    am, bm, spans[i], protectedPixel, x, y, i, finder);
                    if (hasArtifact) {
                        stencil[center] |= ERROR;
                        break;
                    }
                }
            }
        }
    }

    private boolean linearArtifact(int a, int b, float am, float bm, double span, boolean protectedPixel,
                                   int x, int y, int direction, DistanceFinder finder) {
        for (int c = 0; c < 3; c++) {
            int next = (c + 1) % 3;
            float differenceA = pixels[a + next] - pixels[a + c];
            float differenceB = pixels[b + next] - pixels[b + c];
            double t = (double) differenceA / (differenceA - differenceB);
            if (t > ARTIFACT_EPSILON && t < 1 - ARTIFACT_EPSILON) {
                float median = Msdf.median(mix(pixels[a], pixels[b], t), mix(pixels[a + 1], pixels[b + 1], t),
                        mix(pixels[a + 2], pixels[b + 2], t));
                int flags = classify(0, 1, t, am, bm, median, span, protectedPixel);
                if (evaluate(flags, t, a, am, x, y, direction, finder)) return true;
            }
        }
        return false;
    }

    private boolean diagonalArtifact(int a, int b, int c, int d, float am, float dm, double span,
                                     boolean protectedPixel, int x, int y, int direction, DistanceFinder finder) {
        for (int channel = 0; channel < 3; channel++) {
            float abc = pixels[a + channel] - pixels[b + channel] - pixels[c + channel];
            linear[channel] = -pixels[a + channel] - abc;
            quadratic[channel] = pixels[d + channel] + abc;
            extrema[channel] = -.5 * linear[channel] / quadratic[channel];
        }
        for (int channel = 0; channel < 3; channel++) {
            int next = (channel + 1) % 3;
            float da = pixels[a + next] - pixels[a + channel];
            float dbc = pixels[b + next] - pixels[b + channel] + pixels[c + next] - pixels[c + channel];
            float dd = pixels[d + next] - pixels[d + channel];
            int count = Polynomial.quadratic(roots, dd - dbc + da, dbc - da - da, da);
            for (int i = 0; i < count; i++) {
                double t = roots[i];
                if (!(t > ARTIFACT_EPSILON && t < 1 - ARTIFACT_EPSILON)) continue;
                float median = diagonalMedian(a, t);
                int flags = classify(0, 1, t, am, dm, median, span, protectedPixel)
                        | classifyAtExtremum(a, am, dm, t, median, span, protectedPixel, extrema[channel])
                        | classifyAtExtremum(a, am, dm, t, median, span, protectedPixel, extrema[next]);
                if (evaluate(flags, t, a, am, x, y, direction, finder)) return true;
            }
        }
        return false;
    }

    private int classifyAtExtremum(int a, float am, float dm, double t, float median, double span,
                                   boolean protectedPixel, double extremum) {
        if (!(extremum > 0 && extremum < 1)) return 0;
        float value = diagonalMedian(a, extremum);
        return extremum > t ? classify(0, extremum, t, am, value, median, span, protectedPixel)
                : classify(extremum, 1, t, value, dm, median, span, protectedPixel);
    }

    private static int classify(double at, double bt, double t, float am, float bm, float median,
                                double span, boolean protectedPixel) {
        boolean inversion = (am > .5f && bm > .5f && median <= .5f) || (am < .5f && bm < .5f && median >= .5f);
        if (!inversion && (protectedPixel || Msdf.median(am, bm, median) == median)) return 0;
        double aSpan = (t - at) * span;
        double bSpan = (bt - t) * span;
        return median >= am - aSpan && median <= am + aSpan && median >= bm - bSpan && median <= bm + bSpan
                ? CANDIDATE : CANDIDATE | ARTIFACT;
    }

    private boolean evaluate(int flags, double t, int a, float am, int x, int y, int direction, DistanceFinder finder) {
        if ((flags & ARTIFACT) != 0) return true;
        if (finder == null || (flags & CANDIDATE) == 0) return false;

        double dx = t * DX[direction];
        double dy = t * DY[direction];
        interpolate(x + dx, y + dy);
        double weight = (1 - Math.abs(dx)) * (1 - Math.abs(dy));
        for (int channel = 0; channel < 3; channel++) {
            corrected[channel] = (float) (interpolated[channel] + weight * (am - pixels[a + channel]));
        }
        float before = Msdf.median(interpolated[0], interpolated[1], interpolated[2]);
        float after = Msdf.median(corrected[0], corrected[1], corrected[2]);
        Vec2 shapePoint = transform.unproject(x + .5, y + .5)
                .add(new Vec2(dx * (1 / transform.scaleX()), dy * (1 / transform.scaleY())));
        float reference = transform.encode(finder.distance(shapePoint)[0]);
        return IMPROVEMENT_RATIO * Math.abs(after - reference) < Math.abs(before - reference);
    }

    private void interpolate(double x, double y) {
        int left = (int) Math.floor(x);
        int bottom = (int) Math.floor(y);
        double tx = x - left;
        double ty = y - bottom;
        int right = Math.min(left + 1, width - 1);
        int top = Math.min(bottom + 1, height - 1);
        for (int channel = 0; channel < 3; channel++) {
            float low = mix(pixels[3 * (bottom * width + left) + channel],
                    pixels[3 * (bottom * width + right) + channel], tx);
            float high = mix(pixels[3 * (top * width + left) + channel],
                    pixels[3 * (top * width + right) + channel], tx);
            interpolated[channel] = mix(low, high, ty);
        }
    }

    private float diagonalMedian(int a, double t) {
        return (float) Msdf.median(t * (t * quadratic[0] + linear[0]) + pixels[a],
                t * (t * quadratic[1] + linear[1]) + pixels[a + 1],
                t * (t * quadratic[2] + linear[2]) + pixels[a + 2]);
    }

    private float medianAt(int index) {
        return Msdf.median(pixels[index], pixels[index + 1], pixels[index + 2]);
    }

    private static float mix(float a, float b, double t) {
        return (float) ((1 - t) * a + t * b);
    }
}
