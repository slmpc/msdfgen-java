plugins {
    `java-library`
    `maven-publish`
}

group = "io.github.slmpc"
version = "0.1.0"

java {
    withSourcesJar()
}

tasks.withType<JavaCompile>().configureEach {
    options.release.set(17)
    options.encoding = "UTF-8"
}

tasks.withType<Jar>().configureEach {
    from("LICENSE") { into("META-INF") }
}

tasks.jar {
    manifest.attributes("Automatic-Module-Name" to "io.github.slmpc.msdfgen")
}

repositories {
    mavenCentral()
}

dependencies {
    testImplementation("junit:junit:4.13.2")
}

publishing {
    providers.gradleProperty("publishRepository").orNull?.let { target ->
        repositories.maven {
            name = "githubPages"
            url = uri(target)
        }
    }
    publications {
        register<MavenPublication>("mavenJava") {
            from(components["java"])
            pom {
                name.set("msdfgen-java")
                description.set("Pure Java port of the msdfgen RGB distance field generator")
                url.set("https://github.com/slmpc/msdfgen-java")
                licenses {
                    license {
                        name.set("MIT")
                        url.set("https://opensource.org/license/mit")
                    }
                }
            }
        }
    }
}
