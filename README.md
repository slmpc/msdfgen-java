# msdfgen-java

A pure Java port of the RGB multi-channel signed distance field generator from
[msdfgen 1.13.1](https://github.com/Chlumsky/msdfgen/tree/ec84cd53590bb114c5a7fa4fe7be5adafec6276a).
The library takes closed contours made of lines and quadratic or cubic Bézier curves. It normalizes
the contours, applies simple edge coloring, combines overlapping contours and corrects
interpolation artifacts. It has no runtime dependencies.

## Gradle dependency

The library runs on JDK 17 or newer.

```kotlin
repositories {
    maven("https://slmpc.github.io/maven-repository/")
}

dependencies {
    implementation("io.github.slmpc:msdfgen-java:0.1.1")
}
```

## Build and publish

Run `bash ./gradlew build`, or `.\gradlew.bat build` on Windows. To populate a checkout of the
Maven repository, pass its path to `publish`.

```powershell
.\gradlew.bat build publish -PpublishRepository=../maven-repository
```

Commit and push the generated artifact files in that checkout to update GitHub Pages.
Use `publishToMavenLocal` for local development.

## Generate an RGB field

```java
import io.github.slmpc.msdfgen.Msdf;
import io.github.slmpc.msdfgen.Shape;

Shape shape = new Shape();
Shape.Contour contour = shape.addContour();
contour.line(0, 0, 16, 0);
contour.quadratic(16, 0, 14, 24, 0, 0);

Msdf.Transform transform = new Msdf.Transform(1, 1, 4, 4, -4, 4);
float[] rgb = Msdf.generate(shape, 24, 24, transform);
```

`Msdf.generate` normalizes contour nesting, which turns a nested contour into a hole. Fonts using
the TrueType nonzero winding rule can contain an overlapping inner fill with the same direction
as its surrounding contour. For outlines whose outer contours already have positive winding, use
`Msdf.generateOverlapping` instead to retain those relative contour directions:

```java
float[] rgb = Msdf.generateOverlapping(shape, 24, 24, transform);
```

Quadratic curves whose control point coincides with either endpoint are handled as straight line
segments; this avoids spurious coverage when sampling far beyond an endpoint.

Each output pixel contains three floats in RGB order. The first row is the bottom of the image.
Values can extend outside `[0, 1]`. Clamp them when converting to an 8-bit texture. With a symmetric
range, the median of the three channels is above `0.5` inside the shape and below it outside.

The API starts from an outline. Epsilon uses STB_truetype to obtain those outlines and packs the
generated fields into its glyph atlas.

This Java port is licensed under the MIT License. The published JAR includes the license and
the upstream copyright notice. [LICENSE](LICENSE)
