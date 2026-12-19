package io.github.slmpc.msdfgen;

import java.util.Objects;

/** Generates three-channel signed distance fields from closed outlines. */
public final class Msdf {
    private Msdf() {}

    /**
     * Projects each outline coordinate as {@code scale * (coordinate + translate)}.
     * The distance range is in outline units and maps linearly to [0, 1].
     */
    public record Transform(double scaleX, double scaleY, double translateX, double translateY,
                            double rangeLower, double rangeUpper) {
        public Transform {
            if (!(scaleX > 0 && scaleY > 0) || !Double.isFinite(scaleX) || !Double.isFinite(scaleY)
                    || !Double.isFinite(1 / scaleX) || !Double.isFinite(1 / scaleY)
                    || !Double.isFinite(translateX) || !Double.isFinite(translateY)) {
                throw new IllegalArgumentException("Projection requires finite translation and positive finite scales");
            }
            double range = rangeUpper - rangeLower;
            if (!(range > 0) || !Double.isFinite(range) || !Double.isFinite(1 / range)) {
                throw new IllegalArgumentException("Distance range must be finite and increasing");
            }
        }

        Vec2 unproject(double x, double y) {
            return new Vec2(x / scaleX - translateX, y / scaleY - translateY);
        }

        double distanceScale() {
            return 1 / (rangeUpper - rangeLower);
        }

        float encode(double distance) {
            return (float) (distanceScale() * (distance - rangeLower));
        }
    }

    /**
     * Samples the outline at pixel centers and returns interleaved, unclamped RGB floats in
     * bottom-to-top row order. Each contour is normalized, oriented and edge-colored on a copy.
     * An empty outline generates a black bitmap.
     *
     * @throws IllegalArgumentException if dimensions are nonpositive or a contour is open
     * @throws ArithmeticException if the bitmap size exceeds the array index range
     */
    public static float[] generate(Shape shape, int width, int height, Transform transform) {
        return generate(shape, width, height, transform, false);
    }

    /**
     * Generates an MSDF while preserving the winding direction of every contour supplied by
     * the caller. Use this for TrueType outlines, where overlapping inner fills have the same
     * direction as the surrounding contour. The contours are still normalized and colored on
     * a copy.
     */
    public static float[] generateOverlapping(Shape shape, int width, int height, Transform transform) {
        return generate(shape, width, height, transform, true);
    }

    private static float[] generate(Shape shape, int width, int height, Transform transform,
                                    boolean preserveOrientation) {
        Objects.requireNonNull(shape, "shape");
        Objects.requireNonNull(transform, "transform");
        if (width <= 0 || height <= 0) throw new IllegalArgumentException("Bitmap dimensions must be positive");
        Outline outline = new Outline(shape, preserveOrientation);
        float[] pixels = new float[Math.multiplyExact(3, Math.multiplyExact(width, height))];
        if (outline.contours().isEmpty()) return pixels;

        DistanceFinder finder = new DistanceFinder(outline, true);
        for (int y = 0; y < height; y++) {
            int step = (y & 1) == 0 ? 1 : -1;
            int x = step == 1 ? 0 : width - 1;
            for (int column = 0; column < width; column++, x += step) {
                double[] rgb = finder.distance(transform.unproject(x + .5, y + .5));
                int index = 3 * (y * width + x);
                for (int c = 0; c < 3; c++) pixels[index + c] = transform.encode(rgb[c]);
            }
        }
        new ErrorCorrection(pixels, width, height, transform).correct(outline);
        return pixels;
    }

    static double median(double a, double b, double c) {
        // Match msdfgen's comparison order when interpolation encounters an absent channel.
        double low = b < a ? b : a;
        double high = a < b ? b : a;
        double other = c < high ? c : high;
        return low < other ? other : low;
    }

    static float median(float a, float b, float c) {
        return (float) median((double) a, b, c);
    }
}
