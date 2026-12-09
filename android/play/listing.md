# بيانات صفحة Google Play

- **اسم الحزمة:** com.alatekka.tpmslive
- **الملف:** `tpms-live-play.aab` من Artifacts في GitHub Actions (أو `./gradlew bundlePlayRelease`)
- **الفئة:** Auto & Vehicles (سيارات ومركبات) · **النوع:** تطبيق · **مجاني** · **بلا إعلانات**
- **سياسة الخصوصية:** https://github.com/alatekka/TPMS-RTL433/blob/main/android/PRIVACY.md
- **الصور:** `icon-512.png` · `feature-1024x500.png` · `screen-1.png` … `screen-3.png` (800×1280)

## العربية (ar) — اللغة الافتراضية
**الاسم (30):** مراقب الإطارات TPMS Live

**الوصف القصير (80):** اقرأ ضغط وحرارة إطارات السيارة مباشرة من حساساتها عبر دونجل RTL-SDR

**الوصف الكامل:**
حوّل هاتفك أو جهازك اللوحي إلى جهاز فحص لحساسات ضغط الإطارات (TPMS) باستخدام دونجل RTL-SDR موصول عبر USB OTG.

• شاشة بحث حية تعرض الإشارات على محور التردد والوقت
• بطاقة لكل إطار: الضغط (bar / PSI / kPa) والحرارة وقوة الإشارة
• تمييز الإطارات المؤكدة (نجح فحص CRC) من غير المؤكدة، ودمج القراءات المكررة
• تحليل الإشارات المجهولة: عرض الرمز والسرعة وفك Manchester
• تثبيت إطارات سيارتك وتنبيه عند انقطاع إشارة أي منها 10 دقائق
• سجل يومي وإعادة تشغيله، وتصدير CSV وتقرير للطباعة أو PDF
• مسح عدة ترددات (433.92 و 315 MHz وغيرها)
• يعمل في الخلفية مع إشعار

التعريفات مضمّنة: لا يحتاج روت ولا تطبيق تعريفات منفصلاً. يستخدم محرك rtl_433 المفتوح المصدر.
لا يجمع أي بيانات ولا يتصل بالإنترنت.

يتطلب: دونجل RTL-SDR (RTL2832U) ووصلة OTG، وجهازاً يدعم USB Host.

© على تكّة — alatekka.com · مفتوح المصدر (GPL-3.0)

## English (en-US)
**Title (30):** TPMS Live — Tire Sensors

**Short description (80):** Read tire pressure and temperature live from TPMS sensors with an RTL-SDR dongle

**Full description:**
Turn your phone or tablet into a TPMS (tire pressure sensor) analyzer with an RTL-SDR dongle on USB OTG.

• Live search screen: signals on a frequency-over-time view
• A card for every tire: pressure (bar / PSI / kPa), temperature and signal strength
• Verified frames (valid CRC) kept apart from unverified ones, with duplicates merged
• Unknown-signal analysis: symbol width, rate and Manchester decoding
• Pin your own tires and get a warning when one goes silent for 10 minutes
• Daily logs with replay, CSV export, and a printable / PDF report
• Multi-frequency scan (433.92 MHz, 315 MHz and more)
• Keeps receiving in the background with a notification

Drivers are built in: no root and no separate driver app. Powered by the open-source rtl_433 engine.
Collects no data and does not connect to the internet.

Requires an RTL-SDR (RTL2832U) dongle, an OTG adapter and a device with USB host support.

© Alatekka — alatekka.com · Open source (GPL-3.0)

## نموذج أمان البيانات (Data safety)
- هل يجمع التطبيق أو يشارك أي نوع من بيانات المستخدم؟ **لا**
- (فلا أسئلة تشفير أو حذف بعد ذلك)

## إذن خدمة المقدمة (Foreground service: connectedDevice)
- **الوصف:** يستقبل التطبيق إشارات حساسات الإطارات باستمرار من دونجل RTL-SDR موصول عبر USB، وتستمر
  المراقبة وتنبيه انقطاع الإشارة والشاشة مطفأة. يمكن للمستخدم إيقافها من الإشعار.
- **Description:** The app continuously receives tire-sensor signals from an RTL-SDR dongle connected over
  USB; monitoring and the lost-signal warning continue while the screen is off. The user can stop it from
  the notification.
- **فيديو:** مطلوب رابط فيديو قصير يُظهر التطبيق يستقبل والشاشة مطفأة والإشعار ظاهر.

## تصنيف المحتوى
أداة (Utility)، بلا عنف أو محتوى للبالغين أو تواصل بين المستخدمين أو مشتريات أو موقع جغرافي.

## الجمهور المستهدف
18+ (أداة تقنية للسيارات)، غير موجّه للأطفال.
