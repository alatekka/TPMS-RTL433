import java.util.Properties

plugins {
    id("com.android.application")
}

// توقيع الإصدار (اختياري): keystore.properties بجانب هذا الملف، أو متغيرات البيئة في CI.
// بدونه تُوقّع نسخة release بمفتاح debug لتبقى قابلة للتثبيت.
val signing = Properties().apply {
    val f = rootProject.file("keystore.properties")
    if (f.exists()) f.inputStream().use { load(it) }
    System.getenv("TPMS_KEYSTORE")?.let { put("storeFile", it) }
    System.getenv("TPMS_KEYSTORE_PASSWORD")?.let { put("storePassword", it) }
    System.getenv("TPMS_KEY_ALIAS")?.let { put("keyAlias", it) }
    System.getenv("TPMS_KEY_PASSWORD")?.let { put("keyPassword", it) }
}
val hasSigning = listOf("storeFile", "storePassword", "keyAlias", "keyPassword").all { !signing.getProperty(it).isNullOrBlank() }

android {
    namespace = "com.alatekka.tpmslive"
    compileSdk = 36
    ndkVersion = "28.2.13676358"

    defaultConfig {
        applicationId = "com.alatekka.tpmslive"
        minSdk = 26
        targetSdk = 36
        versionCode = (System.getenv("TPMS_VERSION_CODE") ?: "1").toInt()
        versionName = System.getenv("TPMS_VERSION_NAME") ?: "1.0.0"

        ndk { abiFilters += listOf("arm64-v8a", "armeabi-v7a", "x86_64") }
        externalNativeBuild {
            cmake {
                arguments += listOf("-DANDROID_STL=none", "-DTPMS_THIRD_PARTY=${rootProject.file("third_party").absolutePath.replace('\\', '/')}")
                cFlags += listOf("-O2")
            }
        }
    }

    // نسختان: github (تحدّث نفسها من GitHub Releases) و play (لـ Google Play: بلا تحديث ذاتي،
    // فسياسة المتجر تمنع تثبيت التحديثات من خارجه، وبلا إذن تثبيت الحزم)
    flavorDimensions += "store"
    productFlavors {
        create("github") { dimension = "store"; buildConfigField("boolean", "SELF_UPDATE", "true") }
        create("play") { dimension = "store"; buildConfigField("boolean", "SELF_UPDATE", "false") }
    }
    buildFeatures { buildConfig = true }

    externalNativeBuild {
        cmake {
            path = file("src/main/cpp/CMakeLists.txt")
            version = "3.22.1"
        }
    }

    signingConfigs {
        if (hasSigning) create("release") {
            storeFile = rootProject.file(signing.getProperty("storeFile"))
            storePassword = signing.getProperty("storePassword")
            keyAlias = signing.getProperty("keyAlias")
            keyPassword = signing.getProperty("keyPassword")
        }
    }

    buildTypes {
        // نفس المفتاح لـ debug (إن وُجد): نسخة الاختبار ونسخة الإصدار تُثبّت إحداهما فوق الأخرى
        debug { if (hasSigning) signingConfig = signingConfigs.getByName("release") }
        release {
            isMinifyEnabled = false
            signingConfig = if (hasSigning) signingConfigs.getByName("release") else signingConfigs.getByName("debug")
        }
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }

    packaging { jniLibs { useLegacyPackaging = false } }
}

// اسم ثابت للملف الناتج: tpms-live-<github|play>-<debug|release>.apk و .aab
base.archivesName.set("tpms-live")

dependencies {
    implementation("androidx.core:core:1.13.1")     // FileProvider لمشاركة CSV والتقارير
}
