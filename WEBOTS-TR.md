# Webots / AMR V1 geri besleme deneyleri

ZIP'i ayrı bir klasöre tamamen çıkar. Webots üzerinden File → Open World ile aç. Python modülleri proje kökünden alındığı için webots klasörünü tek başına taşıma.

1. webots/worlds/amr_v1.wbt önceki açık çevrim deneyi.
2. webots/worlds/amr_turn.wbt aynı düz hız profili, ardından IMU ile başlangıç yönüne göre +90° dönüş. 0,5° hata bandında 0,4 saniye kalınca durur. Yarım saniye sonra son açı hatasını ayrıca raporlar. 15 saniyede TIMEOUT verirse hedefe ulaşamadı.
3. webots/worlds/amr_route.wbt üç yeşil hedefi sırayla izler. Hedefler metre olarak (2,0), (2,2), (4,2). 5 cm geçiş eşiği tahmini konuma uygulanır. Gerçek GPS hatası daha büyük olabilir. Süre sınırı 60 saniye. Engel algılama yok.

Her testi başlangıçtan çalıştır. Hedefe ulaşıldığında motorlar durur, simülasyon saati devam edebilir. Tekrar için dünyayı yeniden yükle.

## Kod rehberi

webots/controllers/amr_feedback/amr_feedback.py dosyasındaki Feedback sınıfında:

- estimate, encoder açı farklarını kesirli sayıma, IMU yaw farkını ortalama rad/s değerine çevirir. Bu IMU verisi fiziksel jiroskop gürültüsünü modellemez. Konum başlangıcı (0,0,0) kabul edilir.
- turn, PIDController sınıfını Kp=2, Ki=Kd=0 ile yön kontrolü için kullanır. Açısal hız sınırı eski testteki π/4 rad/s. Düz hareket zaman tabanlı kalır.
- follow, GoToGoalController ve SensorFusion ile çalışır. Her hedefte dönüş açısını ayrıca sabitlemez.
- step, Robot.inverse_kinematics çıktısını RPM'den rad/s'ye çevirir. Webots motor hız komutunu uygular. Eski motor modeline ait PID kazançları burada kullanılmaz.
- main, Webots sensörlerini okur. GPS değerlendirme içindir. Encoder turn tekerleklerden hesaplanan yön değişimidir. IMU turn başlangıçtan itibaren ölçülen yön değişimidir.

Kök dizinde python -m unittest tests.test_webots_feedback ile kinematik testler çalışır. Bu testlerde dönüş kazancı 1 ve 0,91 olarak denenir. Webots fiziği, temas, atalet veya gerçek sensör davranışı bu testlere dahil değildir.
