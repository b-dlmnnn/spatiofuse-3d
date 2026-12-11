#pragma once

#include <cmath>
#include <algorithm>

namespace spatiofuse::fusion {

// Fiziksel Kamera ve Radyometrik Sahne Parametreleri (OptoCalib-Lab Foton Butcesi Modeli)
struct RadiometricCameraSpec {
    double pixel_pitch_um{3.75};   // Piksel boyutu (mikrometre)
    double f_number{1.8};          // Lens diyafram acikligi (f/#)
    double exposure_ms{10.0};      // Pozlama suresi (milisaniye)
    double quantum_efficiency{0.65}; // Sensor kuantum verimliligi (QE)
    double read_noise_e{2.2};      // Okuma gurultusu (elektron RMS)
    double dark_current_e_s{0.5};  // Karanlik akim (elektron/sn)
    double scene_albedo{0.18};     // Ortalama sahne yansiticiligi (%18 gri)
};

struct PhotometricFusionMetrics {
    double ambient_lux{100.0};
    double photons_per_pixel{0.0};
    double electrons_signal{0.0};
    double camera_snr_linear{0.0};
    double camera_snr_db{0.0};
    double sigma_cam_m{0.15};      // Kameradan turetilen 3B konum belirsizligi (metre)
    double sigma_lidar_m{0.08};    // LiDAR olcum belirsizligi (metre)
    double fused_variance_m2{0.0}; // Ters-varyans agirlikli birlesik R kovaryansi
    double lidar_weight{0.5};      // Analitik ters-varyans agirligi: w_L = var_C / (var_C + var_L)
};

class PhotometricAdaptiveController {
public:
    // Sahne aydinlatmasindan (Lux) -> Foton sayisi -> Poisson-Gauss SNR -> Kalman R kovaryansi zinciri
    static PhotometricFusionMetrics computeSensorCovariance(
        double ambient_lux,
        const RadiometricCameraSpec& spec = RadiometricCameraSpec{},
        double sigma_lidar_m = 0.08
    ) {
        PhotometricFusionMetrics m;
        m.ambient_lux = std::max(1e-4, ambient_lux);
        m.sigma_lidar_m = sigma_lidar_m;

        // 1. Radyometrik Foton Akisi Modeli: Lux -> Piksel basina dusen foton sayisi
        // Yaklasik 1 lux ~ 4.5e11 foton/(m^2 * s) gorunur bant donusumu ve lens f/# iletimi
        double pixel_area_m2 = (spec.pixel_pitch_um * 1e-6) * (spec.pixel_pitch_um * 1e-6);
        double lens_throughput = (M_PI * spec.scene_albedo) / (4.0 * spec.f_number * spec.f_number);
        double exposure_s = spec.exposure_ms * 1e-3;
        double photon_irradiance = m.ambient_lux * 4.5e11;

        m.photons_per_pixel = photon_irradiance * pixel_area_m2 * lens_throughput * exposure_s;
        m.electrons_signal = m.photons_per_pixel * spec.quantum_efficiency;

        // 2. Poisson Shot-Noise + Karanlik Akim + Okuma Gurultusu (OptoCalib Forward Model)
        double shot_var = m.electrons_signal;
        double dark_var = spec.dark_current_e_s * exposure_s;
        double read_var = spec.read_noise_e * spec.read_noise_e;
        double total_noise_e = std::sqrt(shot_var + dark_var + read_var);

        m.camera_snr_linear = m.electrons_signal / std::max(1e-6, total_noise_e);
        m.camera_snr_db = 20.0 * std::log10(std::max(1e-3, m.camera_snr_linear));

        // 3. SNR -> 3B Konum Belirsizligi (Cramer-Rao Alt Siniri yaklasimi: sigma_cam ~ 1 / SNR)
        // Yuksek SNR'da baz belirsizlik 0.12 m, dusuk SNR'da belirsizlik fiziksel olarak buyur
        m.sigma_cam_m = std::clamp(0.12 + (1.8 / std::max(0.25, m.camera_snr_linear)), 0.12, 4.50);

        // 4. Analitik Ters-Varyans Agirliklandirmasi (Inverse-Variance Optimal Fusion)
        double var_c = m.sigma_cam_m * m.sigma_cam_m;
        double var_l = sigma_lidar_m * sigma_lidar_m;
        m.lidar_weight = var_c / (var_c + var_l);
        m.fused_variance_m2 = (var_c * var_l) / (var_c + var_l);

        return m;
    }
};

} // namespace spatiofuse::fusion
