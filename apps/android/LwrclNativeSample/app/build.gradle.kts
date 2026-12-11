plugins {
    id("com.android.application")
}

val lwrclBackend = (findProperty("lwrcl.backend") as String?) ?: "zenoh"
val lwrclAndroidRoot = (findProperty("lwrcl.androidRoot") as String?) ?: "/opt/android"
val lwrclAbis = ((findProperty("lwrcl.abis") as String?) ?: "arm64-v8a")
    .split(",").map { it.trim() }.filter { it.isNotEmpty() }

// Shared libraries of the lwrcl Android prefix (lwrcl, message types,
// yaml-cpp, the middleware) are staged here and packaged into the APK.
val lwrclJniLibsDir = layout.buildDirectory.dir("generated/lwrclJniLibs")

val stageLwrclLibs by tasks.registering(Sync::class) {
    lwrclAbis.forEach { abi ->
        val libDir = file("$lwrclAndroidRoot/$lwrclBackend/$abi/lib")
        doFirst {
            if (!libDir.isDirectory) {
                throw GradleException(
                    "lwrcl for Android not found: $libDir\n" +
                    "Build it first: ANDROID_ABI=$abi ./build_all_android.sh $lwrclBackend"
                )
            }
        }
        from(libDir) {
            include("*.so")
            into(abi)
        }
    }
    into(lwrclJniLibsDir)
}

android {
    namespace = "com.example.lwrcl.nativesample"
    compileSdk = 35
    ndkVersion = (findProperty("lwrcl.ndkVersion") as String?) ?: "28.2.13676358"

    defaultConfig {
        applicationId = "com.example.lwrcl.nativesample"
        minSdk = 31          // must be >= ANDROID_API used for the lwrcl build
        targetSdk = 35
        versionCode = 1
        versionName = "1.0"

        ndk {
            abiFilters += lwrclAbis
        }
        externalNativeBuild {
            cmake {
                arguments += listOf(
                    "-DANDROID_STL=c++_shared",
                    "-DLWRCL_BACKEND=$lwrclBackend",
                    "-DLWRCL_ANDROID_ROOT=$lwrclAndroidRoot",
                )
            }
        }
    }

    externalNativeBuild {
        cmake {
            path = file("src/main/cpp/CMakeLists.txt")
            version = "3.22.1"
        }
    }

    sourceSets["main"].jniLibs.srcDir(lwrclJniLibsDir)

    packaging {
        jniLibs {
            // AGP may also package the IMPORTED CMake libraries; keep one copy.
            pickFirsts += "**/*.so"
        }
    }

    buildTypes {
        release {
            isMinifyEnabled = false
            signingConfig = signingConfigs.getByName("debug")
        }
    }
}

tasks.named("preBuild") {
    dependsOn(stageLwrclLibs)
}
