#pragma once
// Lidar-paikannus: partikkelisuodin (Monte Carlo localization, MCL) tunnetulla kartalla.
// Korvaa "tosipaikka + kohina" -paikannuksen: tuottaa auton paikan ja suunnan, jotka
// syötetään EKF:lle (CarEstimator::updatePose) kuten mikä tahansa paikannus.
//
// Partikkeli = [x, y, yaw] TAKA-AKSELILLA (sama vertailupiste kuin CarModel ja EKF).
//
// Ennustus (predict, joka anturiaskeleella ~100 Hz): pyörien nopeus ja gyro (raaka, bias
//   mukana; bias 0.02 rad/s on pieni verrattuna liikekohinaan) + satunnainen kohina, joka
//   levittää partikkelit mallivirheen (luisto, bias, aikaleimat) kattamiseksi.
// Korjaus (update, joka lidar-pyyhkäisyllä): säteiden odotettu pituus kartasta
//   (OccupancyMap::rayCast) verrataan mitattuun; painot sädemallilla
//   p(r | r̂) = hitWeight · N(r − r̂; σ_hit) + (1 − hitWeight) / rangeMax
//   (osuma kohinalla + tasainen "satunnainen mittaus", esim. ihminen tai heijastus).
//   Säteet oletetaan riippumattomiksi, mikä ei pidä paikkaansa; siksi tulon eksponentti
//   likelihoodExponent < 1 (muuten painot kärjistyvät ja suodin "lukittuu" liian varmaksi).
// Uudelleenotanta (systemaattinen), kun tehollinen otoskoko < resampleThreshold · N.
//
// Viive: partikkelit ovat "nyt" (viimeisin ennustus), mutta pyyhkäisy on otettu aiemmin.
// update() saa liikkeen pyyhkäisyhetkestä nykyhetkeen (motionSinceScan, auton
// koordinaatistossa pyyhkäisyhetkellä, odometriasta) ja vertaa pyyhkäisyä partikkelin
// paikkaan PYYHKÄISYHETKELLÄ. Ilman tätä Gazebossa paikka jäi ~18 ms jälkeen (7 cm, 2026-12-11).
//
// Ei vielä: globaali paikannus (alkupaikka annetaan, kuten oikeassa autossa RVizistä)
// eikä toipuminen kaappauksesta (satunnaiset partikkelit, kun painot romahtavat).

#include "lidar.hpp"
#include "occupancy_map.hpp"
#include "pose2d.hpp"

#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

struct ParticleFilterConfig {
    int particles = 800;
    int beamStride = 18;  // joka 18. säde (1081 -> 60); ohittaa myös reunasäteet (ks. lidar.hpp)
    double sigmaHit = 0.08;            // [m] lidar 0.02 m + kartan diskretointi + paikan hajonta
    double hitWeight = 0.9;            // osuman osuus sädemallissa
    double likelihoodExponent = 0.3;   // säteiden riippuvuuden kompensointi (ks. yllä)
    double resampleThreshold = 0.5;
    // Liikekohina: keskihajonta per √s, kasvaa nopeuden mukana (luisto kasvaa vauhdissa).
    double posNoise = 0.04, posNoisePerSpeed = 0.03;  // [m/√s], [m/√s per m/s] (sivusuunta)
    // Ajosuunta (auton x-akseli) erikseen: pyöräanturi mittaa sen suoraan. < 0: posNoise*.
    // Omassa simulaattorissa 0.01 / 0.005 paransi paikannusta pitkillä suorilla (hairpin
    // 4.0 -> 3.0 cm rms tunnetulla kartalla, 16 -> 14 cm SLAM-kartalla; 2026-12-11), mutta
    // oletus on ennallaan, kunnes se on kokeiltu Gazebossa, jossa pyörät luistavat.
    double alongNoise = -1.0, alongNoisePerSpeed = -1.0;
    double yawNoise = 0.04, yawNoisePerSpeed = 0.03;  // [rad/√s], [rad/√s per m/s]
};

class ParticleFilter {
public:
    ParticleFilter(const OccupancyMap& map, LidarSpec lidar = {}, ParticleFilterConfig config = {}, unsigned seed = 3)
        : map_(map), lidar_(lidar), cfg_(config), rng_(seed)
    {
    }

    // Alkupaikka (taka-akseli) ja sen epävarmuus.
    void initialize(const Pose2D& pose, double posStd = 0.1, double yawStd = 0.05)
    {
        particles_.resize(cfg_.particles);
        logWeights_.assign(cfg_.particles, -std::log(static_cast<double>(cfg_.particles)));  // tasapainot 1/N
        for (auto& p : particles_)
            p = {pose.x + posStd * normal_(rng_), pose.y + posStd * normal_(rng_), pose.yaw + yawStd * normal_(rng_)};
        initialized_ = true;
    }

    bool initialized() const { return initialized_; }

    // speed [m/s] (pyörät), yawRate [rad/s] (gyro), dt [s].
    void predict(double speed, double yawRate, double dt)
    {
        if (!initialized_ || dt <= 0.0) return;
        const double sq = std::sqrt(dt), v = std::abs(speed);
        const double sPos = (cfg_.posNoise + cfg_.posNoisePerSpeed * v) * sq;
        const double sAlong = cfg_.alongNoise < 0.0 ? sPos : (cfg_.alongNoise + cfg_.alongNoisePerSpeed * v) * sq;
        const double sYaw = (cfg_.yawNoise + cfg_.yawNoisePerSpeed * v) * sq;
        for (auto& p : particles_) {
            const double c = std::cos(p.yaw), s = std::sin(p.yaw);
            const double nAlong = sAlong * normal_(rng_), nLat = sPos * normal_(rng_);
            p.x += speed * c * dt + c * nAlong - s * nLat;
            p.y += speed * s * dt + s * nAlong + c * nLat;
            p.yaw += yawRate * dt + sYaw * normal_(rng_);
        }
    }

    // motionSinceScan: auton liike pyyhkäisyhetkestä nykyhetkeen; x eteen, y vasemmalle
    // pyyhkäisyhetken koordinaatistossa [m], yaw = kääntymä [rad]. Oletus: ei viivettä.
    void update(const LidarScan& scan, const Pose2D& motionSinceScan = {})
    {
        if (!initialized_) return;
        const double uniform = (1.0 - cfg_.hitWeight) / lidar_.rangeMax;
        const double norm = cfg_.hitWeight / (cfg_.sigmaHit * std::sqrt(2.0 * 3.14159265358979323846));
        const double inv2s2 = 1.0 / (2.0 * cfg_.sigmaHit * cfg_.sigmaHit);
        for (size_t k = 0; k < particles_.size(); ++k) {
            const Pose2D p = poseAtScan(particles_[k], motionSinceScan);
            const double ox = p.x + lidar_.mountOffset * std::cos(p.yaw);
            const double oy = p.y + lidar_.mountOffset * std::sin(p.yaw);
            double logLikelihood = 0.0;
            for (int i = cfg_.beamStride / 2; i < lidar_.beams; i += cfg_.beamStride) {
                double measured = scan.ranges[i];
                if (!std::isfinite(measured) || measured > lidar_.rangeMax) measured = lidar_.rangeMax;
                if (measured < lidar_.rangeMin) continue;  // liian lähellä: ei luotettava
                const double expected = map_.rayCast(ox, oy, p.yaw + lidar_.angle(i), lidar_.rangeMax);
                const double e = measured - expected;
                logLikelihood += std::log(norm * std::exp(-e * e * inv2s2) + uniform);
            }
            logWeights_[k] += cfg_.likelihoodExponent * logLikelihood;
        }
        normalize();
        if (effectiveSampleSize() < cfg_.resampleThreshold * particles_.size()) resample();
    }

    // Painotettu keskiarvo (suunta ympyräkeskiarvona).
    Pose2D estimate() const
    {
        Pose2D m;
        double s = 0.0, c = 0.0;
        for (size_t k = 0; k < particles_.size(); ++k) {
            const double w = std::exp(logWeights_[k]);
            m.x += w * particles_[k].x;
            m.y += w * particles_[k].y;
            s += w * std::sin(particles_[k].yaw);
            c += w * std::cos(particles_[k].yaw);
        }
        m.yaw = std::atan2(s, c);
        return m;
    }

    double effectiveSampleSize() const
    {
        double sum2 = 0.0;
        for (double lw : logWeights_) sum2 += std::exp(2.0 * lw);
        return 1.0 / sum2;
    }

    const std::vector<Pose2D>& particles() const { return particles_; }

    // Partikkelin paikka pyyhkäisyhetkellä: nykypaikasta peruutetaan liike m.
    static Pose2D poseAtScan(const Pose2D& now, const Pose2D& m)
    {
        const double yaw = now.yaw - m.yaw;
        return {now.x - (m.x * std::cos(yaw) - m.y * std::sin(yaw)),
                now.y - (m.x * std::sin(yaw) + m.y * std::cos(yaw)), yaw};
    }

private:
    // Painot normalisoidaan log-avaruudessa (summa 1), ettei exp alivuoda.
    void normalize()
    {
        const double maxLog = *std::max_element(logWeights_.begin(), logWeights_.end());
        double sum = 0.0;
        for (double lw : logWeights_) sum += std::exp(lw - maxLog);
        const double logSum = maxLog + std::log(sum);
        for (double& lw : logWeights_) lw -= logSum;
    }

    // Systemaattinen uudelleenotanta: yksi satunnaisluku, N tasavälistä osoitinta.
    void resample()
    {
        const size_t n = particles_.size();
        std::vector<Pose2D> next(n);
        const double step = 1.0 / n;
        double pointer = std::uniform_real_distribution<double>(0.0, step)(rng_);
        double cumulative = std::exp(logWeights_[0]);
        size_t j = 0;
        for (size_t k = 0; k < n; ++k) {
            while (pointer > cumulative && j + 1 < n) cumulative += std::exp(logWeights_[++j]);
            next[k] = particles_[j];
            pointer += step;
        }
        particles_.swap(next);
        logWeights_.assign(n, -std::log(static_cast<double>(n)));
    }

    const OccupancyMap& map_;
    LidarSpec lidar_;
    ParticleFilterConfig cfg_;
    std::mt19937 rng_;
    std::normal_distribution<double> normal_{0.0, 1.0};
    std::vector<Pose2D> particles_;
    std::vector<double> logWeights_;
    bool initialized_ = false;
};
