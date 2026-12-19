package io.github.slmpc.msdfgen;

import org.junit.Test;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;

public class MsdfTest {
    private static final Msdf.Transform TRANSFORM = new Msdf.Transform(1, 1, 4, 4, -4, 4);

    @Test
    public void orientsNestedContoursAndPreservesBottomUpOrder() {
        Shape shape = new Shape();
        rectangle(shape, 0, 0, 16, 14);
        rectangle(shape, 2, 2, 14, 9);
        float[] pixels = Msdf.generate(shape, 24, 22, TRANSFORM);

        assertEquals(.5625f, medianAt(pixels, 24, 10, 5), 1e-6f);
        assertEquals(.0625f, medianAt(pixels, 24, 10, 9), 1e-6f);
        assertEquals(.8125f, medianAt(pixels, 24, 10, 15), 1e-6f);
        assertEquals(.4375f, medianAt(pixels, 24, 10, 18), 1e-6f);
        assertArrayEquals(pixels, Msdf.generate(shape, 24, 22, TRANSFORM), 0f);
    }

    @Test
    public void samplesQuadraticAndLinearEdgesAtPixelCenters() {
        Shape shape = new Shape();
        Shape.Contour contour = shape.addContour();
        contour.quadratic(0, 0, 8, 25, 16, 0);
        contour.line(16, 0, 0, 0);

        float[] pixels = Msdf.generate(shape, 24, 22, TRANSFORM);
        assertEquals(.4375f, medianAt(pixels, 24, 11, 3), 1e-6f);
        assertEquals(.5625f, medianAt(pixels, 24, 11, 4), 1e-6f);
        assertTrue(medianAt(pixels, 24, 11, 14) > .5f);
        assertTrue(medianAt(pixels, 24, 11, 18) < .5f);
    }

    @Test
    public void treatsQuadraticWithCoincidentEndpointControlAsLine() {
        Vec2 start = new Vec2(10, 10);
        Vec2 end = new Vec2(9, 0);
        Edge startControl = new Edge(Edge.WHITE, start, start, end);
        Edge endControl = new Edge(Edge.WHITE, start, end, end);
        assertEquals(1, startControl.degree);
        assertEquals(1, endControl.degree);

        Shape shape = new Shape();
        Shape.Contour contour = shape.addContour();
        contour.quadratic(10, 10, 10, 10, 9, 0);
        contour.line(9, 0, 0, 0);
        contour.line(0, 0, 0, 10);
        contour.line(0, 10, 10, 10);

        float[] pixels = Msdf.generate(shape, 30, 30, TRANSFORM);

        assertTrue(medianAt(pixels, 30, 10, 10) > .5f);
        // This point lies above the contour, on the interior half-plane of the extended edge.
        assertTrue(medianAt(pixels, 30, 14, 15) < .5f);
    }

    @Test
    public void generatesOverlappingSameDirectionContoursAsUnion() {
        Shape shape = new Shape();
        positiveRectangle(shape, 0, 0, 16, 14);
        positiveRectangle(shape, 2, 2, 14, 9);

        float[] standard = Msdf.generate(shape, 24, 22, TRANSFORM);
        float[] overlapping = Msdf.generateOverlapping(shape, 24, 22, TRANSFORM);

        assertTrue(medianAt(standard, 24, 10, 9) < .5f);
        assertTrue(medianAt(overlapping, 24, 10, 9) > .5f);
        assertArrayEquals(overlapping, Msdf.generateOverlapping(shape, 24, 22, TRANSFORM), 0f);
    }

    @Test
    public void matchesUpstreamForSingleCubicContour() {
        Shape shape = new Shape();
        shape.addContour().cubic(0, 0, 16, 24, 24, -2, 0, 0);

        float[] pixels = Msdf.generate(shape, 30, 22, TRANSFORM);
        // Reference texels from msdfgen 1.13.1 with winding preprocessing and a range of 8.
        assertRgb(pixels, 30, 4, 4, .5168165f, .5670854f, .5168165f);
        assertRgb(pixels, 30, 5, 6, .4730159f, .8236101f, .4730159f);
        assertRgb(pixels, 30, 18, 11, .5794769f, .5794769f, .5794769f);
        assertRgb(pixels, 30, 23, 10, -.0481478f, -.0481478f, -.0481478f);
    }

    @Test
    public void handlesEmptyAndRejectsOpenOutlines() {
        Shape shape = new Shape();
        assertArrayEquals(new float[12], Msdf.generate(shape, 2, 2, TRANSFORM), 0f);
        shape.addContour().line(0, 0, 1, 2);
        assertThrows(IllegalArgumentException.class, () -> Msdf.generate(shape, 2, 2, TRANSFORM));
    }

    private static void rectangle(Shape shape, double left, double bottom, double right, double top) {
        Shape.Contour contour = shape.addContour();
        contour.line(left, bottom, right, bottom);
        contour.line(right, bottom, right, top);
        contour.line(right, top, left, top);
        contour.line(left, top, left, bottom);
    }

    private static void positiveRectangle(Shape shape, double left, double bottom, double right, double top) {
        Shape.Contour contour = shape.addContour();
        contour.line(left, bottom, left, top);
        contour.line(left, top, right, top);
        contour.line(right, top, right, bottom);
        contour.line(right, bottom, left, bottom);
    }

    private static void assertRgb(float[] pixels, int width, int x, int y, float r, float g, float b) {
        int index = 3 * (y * width + x);
        assertEquals(r, pixels[index], 1e-6f);
        assertEquals(g, pixels[index + 1], 1e-6f);
        assertEquals(b, pixels[index + 2], 1e-6f);
    }

    private static float medianAt(float[] pixels, int width, int x, int y) {
        int index = 3 * (y * width + x);
        return Msdf.median(pixels[index], pixels[index + 1], pixels[index + 2]);
    }
}
