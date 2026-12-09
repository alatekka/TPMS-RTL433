# مراقب الإطارات الحي — أندرويد · TPMS Live for Android

© 2026 على تكّة · Alatekka — https://alatekka.com · GPL-3.0

هاتف أندرويد + دونجل RTL-SDR (RTL2832U) عبر كابل USB OTG = محلل حي لحساسات ضغط الإطارات (TPMS).
نفس الأداة `tools/tpms-live` (server.mjs + index.html) لكن داخل الهاتف.

**المشغّلات داخل التطبيق:** libusb و librtlsdr و rtl_433 مبنية بالـ NDK ومضمّنة في الـ APK.
لا تطبيق «RTL-SDR driver» منفصل ولا root. وصّل الدونجل → أندرويد يعرض فتح التطبيق → وافق → يبدأ الاستقبال.

## الميزات
- شاشة البحث الحية: التردد عبر الزمن لآخر دقيقتين، ومستوى الإشارة فوق الضجيج.
- بطاقات الحساسات: الضغط (bar / PSI / kPa)، الحرارة، البطارية، RSSI/SNR، ومنحنى الضغط.
- مؤكد / غير مؤكد (حقل `mic` = نجح CRC أو Checksum)، وإخفاء القراءات البديلة لنفس الحزمة.
- لوحة التفكيك: البايتات والبتات وكل الحقول ونبضات الحزمة.
- الإشارات المجهولة: عرض الرمز، السرعة، بتات NRZ، فك Manchester إلى Hex، وشكل الموجة.
- سجلات يومية وإعادة تشغيل يوم مسجّل، وتصدير CSV، وتقرير للطباعة / PDF / مشاركة.
- مسح الترددات 433.92 / 434.2 / 433.8 / 315 مع مدة التنقل.
- الإطارات المثبّتة: اسم وموضع (FL/FR/RL/RR/احتياطي)، تظهر أولاً، فلتر «المثبّتة فقط»، وتنبيه «انقطع» بعد 10 دقائق. محفوظة.
- يعمل في الخلفية (إشعار دائم مع زر إيقاف) والشاشة مغلقة.
- التحديث عبر GitHub: يتحقق يومياً من github.com/alatekka/TPMS-RTL433/releases ويثبّت `tpms-live.apk` الأحدث.
- مقارنة ESP32 عبر المنفذ التسلسلي غير موجودة في نسخة أندرويد.

## كيف يعمل
```
MainActivity (WebView: assets/index.html)  ──Android.request/subscribe──►  Engine.kt  (نقل server.mjs)
                                                                              │ bindService
                                                                              ▼
                                       عملية ":sdr": SdrService.kt → UsbManager.openDevice → fd
                                                     → libtpmsnative.so: rtl_433 main()
                                                       librtlsdr → libusb_wrap_sys_device(fd)
                                       stdout/stderr → files/run/out.txt     -W → files/run/pulses.ook
```
- `src/main/cpp/rtlsdr_android.c`: librtlsdr مبنية **بدون تعديل**؛ نداءاتها `libusb_init/open/close/exit`
  تُوجَّه (بتعريفات `-D`) إلى غلاف يفتح الجهاز من الـ fd الذي أعطاه أندرويد.
- rtl_433 يعمل في عملية منفصلة: عند انتهائه أو انهياره تُعاد العملية، كما يعيد server.mjs تشغيل rtl_433.exe.
- `exit()` داخل rtl_433 يصبح `_exit()` (`-Wl,--wrap=exit`) حتى لا تنهار ART عند الخروج.
- rtl_433 يقرأ صيغة الملف من كل كلمات المسار (و`data` في `/data/user/0/...` = CU8)، لذلك يعمل داخل
  `files/run` ويأخذ `-W pulses.ook` كاسم نسبي.

## البناء
يحتاج Android SDK و NDK 28.2.13676358 و CMake 3.22.1 و JDK 17+.
```
cd android
./gradlew assembleGithubDebug     # app/build/outputs/apk/github/debug/tpms-live-github-debug.apk
./gradlew assembleGithubRelease   # app/build/outputs/apk/github/release/tpms-live-github-release.apk
./gradlew bundlePlayRelease       # app/build/outputs/bundle/playRelease/tpms-live-play-release.aab
```
نسختان بنفس الكود: **github** تحدّث نفسها من GitHub Releases، و **play** لـ Google Play بلا تحديث ذاتي ولا
إذن `REQUEST_INSTALL_PACKAGES` (سياسة المتجر). إذن `INTERNET` موجود في الاثنتين لأن rtl_433 (mongoose)
ينقل العينات داخلياً عبر مقبس محلي، وبدونه لا تصل أي عينات ("Input device start failed").
المصادر (libusb 1.0.29، rtl-sdr 2.0.2، rtl_433 25.12) تُنزّل عند أول بناء إلى `android/third_party`
ويُتحقق منها بـ SHA-256.

**التوقيع:** `keystore.properties` بجانب `settings.gradle.kts`:
```
storeFile=release.jks
storePassword=...
keyAlias=...
keyPassword=...
```
أو في GitHub: الأسرار `ANDROID_KEYSTORE_BASE64` و `ANDROID_KEYSTORE_PASSWORD` و `ANDROID_KEY_ALIAS` و `ANDROID_KEY_PASSWORD`.
بدونها تُوقّع نسخة release بمفتاح debug. **التحديث عبر GitHub يحتاج مفتاحاً ثابتاً**: أندرويد لا يقبل
تحديثاً موقّعاً بمفتاح مختلف عن النسخة المثبّتة.

## الإصدار
`.github/workflows/android.yml` يبني عند كل تغيير في `android/`. وسم `v1.2.3` (مع البرنامج الثابت) أو
`android-v1.2.3` يرفق `tpms-live.apk` بالإصدار، ورقم الإصدار في التطبيق يؤخذ من الوسم.
حزمة Google Play (`tpms-live-play.aab`) في ملفات البناء (Artifacts) لكل تشغيل، ورقم versionCode = رقم التشغيل.

## اختبار بدون دونجل (نسخة debug فقط)
ضع ملف عينات IQ في `files/test/` باسم فيه التردد ومعدل العينات، مثل `test_433.92M_1000k.cu8`، فيقرأه
rtl_433 بدل الجهاز ويعيده كل بضع ثوانٍ:
```
adb push test_433.92M_1000k.cu8 /data/local/tmp/
adb shell run-as com.alatekka.tpmslive mkdir -p files/test
adb shell run-as com.alatekka.tpmslive cp /data/local/tmp/test_433.92M_1000k.cu8 files/test/
```
احذف الملف للعودة إلى الدونجل. (ملفات النبضات `.ook` لا تكفي: rtl_433 لا يشغّل مفككات FSK عليها.)
