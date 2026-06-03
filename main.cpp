#include <iostream>
#include <vector>
#include <complex>
#include <cmath>
#include <string>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <chrono>
#include <thread>
#include <algorithm>
#include <rtl-sdr.h>

// ============================================================================
// INTEGRATED USER ALGORITHM ENGINE (dew:: namespace)
// ============================================================================
namespace dew {

using Complex = std::complex<double>;
using std::size_t;

constexpr double PI = 3.14159265358979323846;
constexpr double SPEED_OF_LIGHT = 299792458.0; 
constexpr double EARTH_RADIUS_METERS = 6371000.0; 

inline double degToRad(double degrees) { return degrees * PI / 180.0; }
inline double radToDeg(double radians) { return radians * 180.0 / PI; }

inline double binIndexToHz(size_t binIndex, double sampleRate, size_t fftSize) {
    if (fftSize == 0) throw std::invalid_argument("fftSize must be > 0");
    return (static_cast<double>(binIndex) * sampleRate) / static_cast<double>(fftSize);
}

inline double calculateWavelength(double frequencyHz) {
    if (frequencyHz <= 0.0) throw std::invalid_argument("frequency must be > 0 Hz");
    return SPEED_OF_LIGHT / frequencyHz;
}

inline double normalizeDegrees360(double deg) {
    double d = std::fmod(deg, 360.0);
    if (d < 0) d += 360.0;
    return d;
}

inline std::string escapeXml(const std::string& s) {
    std::string out;
    out.reserve(s.size());
    for (char c : s) {
        switch (c) {
            case '&': out += "&amp;"; break;
            case '<': out += "&lt;"; break;
            case '>': out += "&gt;"; break;
            case '"': out += "&quot;"; break;
            case '\'': out += "&apos;"; break;
            default: out += c; break;
        }
    }
    return out;
}

inline std::pair<double, double> calculateDestination(double startLatDeg, double startLonDeg, double distanceMeters, double bearingDeg) {
    double bearingRad = degToRad(bearingDeg);
    double lat1 = degToRad(startLatDeg);
    double lon1 = degToRad(startLonDeg);
    double dr = distanceMeters / EARTH_RADIUS_METERS;

    double lat2 = std::asin(std::sin(lat1) * std::cos(dr) + std::cos(lat1) * std::sin(dr) * std::cos(bearingRad));
    double lon2 = lon1 + std::atan2(std::sin(bearingRad) * std::sin(dr) * std::cos(lat1),
                                    std::cos(dr) - std::sin(lat1) * std::sin(lat2));

    return { radToDeg(lat2), radToDeg(lon2) };
}

struct SignalInfo {
    size_t index_frequency;            
    double wavelength_m;               
    double horizontal_angle_degrees;   
    double horizontal_angle_magnetic_degrees; 
    double vertical_angle_degrees;     
    double source_altitude_m;          
    double distance_feet;              
    double distance_meters;            
    double horizontal_radians;         
    double parsed_freq_hz; // Added to trace raw matching elements across structures
};

} // namespace dew

// ============================================================================
// HARDWARE CONTROLLER & PRESENTATION LAYER IMPLEMENTATION
// ============================================================================

struct HardwareSnapshot {
    double lat;
    double lon;
    double heading;
};

class RtlsdrDevice {
private:
    rtlsdr_dev_t* dev = nullptr;
    const uint32_t sample_rate = 2048000; 

public:
    bool initHardware(int idx = 0) {
        if (rtlsdr_get_device_count() == 0) {
            std::cerr << "[!] CRITICAL: No physical RTL-SDR sticks identified on USB buses.\n";
            return false;
        }
        if (rtlsdr_open(&dev, idx) < 0) {
            std::cerr << "[!] CRITICAL: Driver acquisition error accessing device index: " << idx << "\n";
            return false;
        }
        rtlsdr_set_sample_rate(dev, sample_rate);
        rtlsdr_set_tuner_gain_mode(dev, 0); // Active Auto-Gain algorithm optimization
        return true;
    }

    // Capture standard time domain raw blocks to convert to complex vectors
    std::vector<dew::Complex> captureTimeDomainBlock(uint32_t target_freq_hz, int block_size = 16384) {
        std::vector<dew::Complex> complex_samples;
        if (rtlsdr_set_center_freq(dev, target_freq_hz) < 0) return complex_samples;
        
        std::this_thread::sleep_for(std::chrono::milliseconds(20)); // Tuning settling window
        rtlsdr_reset_buffer(dev);

        std::vector<uint8_t> raw_buf(block_size);
        int bytes_read = 0;
        
        if (rtlsdr_read_sync(dev, raw_buf.data(), block_size, &bytes_read) == 0 && bytes_read == block_size) {
            complex_samples.reserve(block_size / 2);
            for (int i = 0; i < bytes_read; i += 2) {
                double I = (raw_buf[i] - 127.5) / 127.5;
                double Q = (raw_buf[i+1] - 127.5) / 127.5;
                complex_samples.push_back(dew::Complex(I, Q));
            }
        }
        return complex_samples;
    }

    ~RtlsdrDevice() {
        if (dev) rtlsdr_close(dev);
    }
};

int main() {
    std::cout << "================================================================\n";
    std::cout << "   SDR Multi-Telemetry Framework Engine [dew:: Engine Enabled]  \n";
    std::cout << "================================================================\n\n";

    // Operational Bounds Configurations
    const double MIN_THRESHOLD_AMPLITUDE = 0.35; // Target trigger cutoff
    const uint32_t FREQ_START_HZ = 850000000;   // Sweep target start (850 MHz)
    const uint32_t FREQ_END_HZ   = 860000000;   // Sweep target end (860 MHz)
    const uint32_t STEP_INCREMENT_HZ = 1000000; // 1 MHz steps

    // Mock spatial context changes (Simulating reading input data coordinates over time)
    std::vector<HardwareSnapshot> dynamic_walk = {
        { 34.05223, -118.24368, 45.0 },
        { 34.05290, -118.24210, 135.0 },
        { 34.05150, -118.24100, 315.0 }
    };

    RtlsdrDevice sdr;
    if (!sdr.initHardware(0)) return -1;

    std::vector<dew::SignalInfo> compiled_detections;

    std::cout << "[*] Executing Wideband Spectrum Scan...\n";
    for (uint32_t current_f = FREQ_START_HZ; current_f <= FREQ_END_HZ; current_f += STEP_INCREMENT_HZ) {
        std::cout << "\r    Scanning spectrum space window: " << (current_f / 1e6) << " MHz..." << std::flush;

        std::vector<dew::Complex> iq_stream = sdr.captureTimeDomainBlock(current_f);
        if (iq_stream.empty()) continue;

        // Perform real-time average magnitude vector summation 
        double sum_mag = 0.0;
        for (const auto& c : iq_stream) {
            sum_mag += std::abs(c);
        }
        double avg_magnitude = sum_mag / iq_stream.size();

        // Check if the signal exceeds our power threshold
        if (avg_magnitude > MIN_THRESHOLD_AMPLITUDE) {
            std::cout << "\n[!] Signal hit detected at " << (current_f / 1e6) << " MHz! (Mag: " << avg_magnitude << ")\n";

            // Populate the user's specific structured record
            dew::SignalInfo signal{};
            signal.parsed_freq_hz = current_f;
            signal.wavelength_m = dew::calculateWavelength(current_f);
            
            // Derive distance using log path loss estimations based on structural attenuation
            double r_power = 20.0 * std::log10(avg_magnitude);
            signal.distance_meters = std::clamp(std::pow(10.0, (30.0 - r_power) / 25.0), 5.0, 3000.0);
            signal.distance_feet = signal.distance_meters * 3.28084;
            signal.source_altitude_m = 12.0; 

            // Average out directions relative to your tracking movement steps
            double heading_accumulator = 0.0;
            for (const auto& step : dynamic_walk) {
                heading_accumulator += step.heading;
            }
            signal.horizontal_angle_degrees = dew::normalizeDegrees360(heading_accumulator / dynamic_walk.size());
            
            compiled_detections.push_back(signal);
        }
    }

    // ============================================================================
    // GENERATE EXPORT PRESENTATION MATRIX (.KML DATA STREAM)
    // ============================================================================
    if (!compiled_detections.empty()) {
        std::string out_file = "dew_sdr_map.kml";
        std::ofstream kml(out_file);
        
        kml << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
        kml << "<kml xmlns=\"http://www.opengis.net/kml/2.2\">\n";
        kml << "<Document>\n";
        kml << "  <name>DEW Tracker - Core Map Export</name>\n";
        
        // Use initial physical position coordinates as the measurement origin
        double base_lat = dynamic_walk[0].lat;
        double base_lon = dynamic_walk[0].lon;

        for (const auto& item : compiled_detections) {
            // Apply destination calculations using the structural values 
            auto target_coords = dew::calculateDestination(base_lat, base_lon, item.distance_meters, item.horizontal_angle_degrees);

            kml << "  <Placemark>\n";
            kml << "    <name>Target: " << std::fixed << std::setprecision(2) << (item.parsed_freq_hz / 1e6) << " MHz</name>\n";
            kml << "    <description>\n";
            kml << "       Wavelength: " << std::setprecision(4) << item.wavelength_m << "m\n";
            kml << "       Computed Range to Source: " << std::setprecision(1) << item.distance_feet << " ft\n";
            kml << "    </description>\n";
            kml << "    <Point>\n";
            kml << "      <coordinates>" << std::setprecision(6) << target_coords.second << "," << target_coords.first << "," << item.source_altitude_m << "</coordinates>\n";
            kml << "    </Point>\n";
            kml << "  </Placemark>\n";
        }

        kml << "</Document>\n";
        kml << "</kml>\n";
        kml.close();
        std::cout << "\n\n[+] Integration complete. Multi-point data written out to: " << out_file << "\n";
    } else {
        std::cout << "\n\n[-] No spectrum anomalies exceeded the threshold values. KML export skipped.\n";
    }

    return 0;
}
