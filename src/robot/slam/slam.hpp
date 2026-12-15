#pragma once
// Graph SLAM kartoituskierrokselle: lidar + odometria (pyörien nopeus, gyro) -> ruudukkokartta.
//
// Etuosa (addScan, lidarin tahdissa):
//   - Avainkehys, kun auto on liikkunut keyframeDistance tai kääntynyt keyframeAngle
//     edellisestä (odometrialla). Muut pyyhkäisyt ohitetaan.
//   - Ennuste = edellinen avainkehys ⊕ odometria. Sovitus (scan_matcher.hpp: refine)
//     paikalliseen karttaan = viimeisten submapKeyframes avainkehyksen osumat; odometria
//     priorina (pitkä suora: pyyhkäisy ei rajoita ajosuuntaa).
//   - Reuna edelliseen avainkehykseen: sovituksen suhteellinen asento, informaatio =
//     sovituksen informaatio · informationScale (säteet eivät ole riippumattomia).
// Silmukan sulkeminen (joka avainkehyksellä, kun ehdokas löytyy):
//   - Ehdokas = lähin avainkehys, joka on vähintään loopMinSeparation kehystä vanhempi ja
//     enintään loopSearchRadius päässä nykyisestä arviosta.
//   - Raakahaku (search) ehdokkaan ympäristön karttaan ±loopWindow, ±loopAngularWindow;
//     hyväksytään, jos inlierit ≥ loopMinInliers eikä pyyhkäisy ole degeneroitunut
//     (informaation pienin / suurin paikkaominaisarvo ≥ loopMinConditioning: pitkällä
//     suoralla sovitus voi liukua ajosuuntaan).
//   - Hyväksytty -> robusti reuna (Cauchy), informaatio pyyhkäisystä (anisotrooppinen),
//     ja koko graafin optimointi (PoseGraph).
// Sovitus hylkää pisteet, jotka ovat yli 0.15 m kartasta (MatchConfig::outlierDistance).
// Kartta (buildMap): kaikki avainkehykset optimoiduista asennoista log-odds-ruudukkoon
//   (säde vapaa, päätepiste varattu), tulos ROSin map_server-muodossa (writeMapServer).
//
// Koordinaatisto: kartan origo = ensimmäisen avainkehyksen asento (initialPose, oletus 0).
// Asennot TAKA-AKSELILLA; lidar on LidarSpec::mountOffset sen edellä.
// Pyyhkäisyn liikevääristymää (auto liikkuu pyyhkäisyn aikana, 25 ms) ei korjata.

#include "../localization/lidar.hpp"
#include "../localization/pose2d.hpp"
#include "pose_graph.hpp"
#include "scan_matcher.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <string>
#include <vector>

struct SlamConfig {
    double keyframeDistance = 0.25;  // [m]
    double keyframeAngle = 0.15;     // [rad]
    int submapKeyframes = 30;        // paikallinen kartta: viimeiset N avainkehystä (~7 m)
    int beamStride = 4;              // sovitukseen joka 4. säde (1081 -> 270)
    double fieldResolution = 0.05;   // [m]
    // Odometrian epävarmuus avainkehysten välillä: keskihajonta = vakio + kerroin · matka.
    // Gyro on avainkehysten välillä hyvin tarkka (100 Hz, kohina 0.01 rad/s -> ~4e-4 rad),
    // ja tiukka kulmapriori on tärkeä: väljällä (0.01 + 0.03/m) sovituksen pieni
    // systemaattinen kulmavirhe mutkissa kertyi −0.4 rad:iin kierroksella (2026-12-11).
    // Huom: Gazebossa pyörät luistavat; paikkaprioria voi joutua väljentämään.
    double odomPosStd = 0.01, odomPosStdPerMeter = 0.02;   // [m], [m/m]
    double odomYawStd = 0.001, odomYawStdPerMeter = 0.002; // [rad], [rad/m]
    double informationScale = 0.1;   // sovituksen informaation skaalaus reunalle (ks. yllä)
    int loopMinSeparation = 60;      // avainkehystä (~15 m)
    double loopSearchRadius = 3.0;   // [m]
    double loopWindow = 1.0;         // [m] raakahaun ikkuna ±
    double loopAngularWindow = 0.3;  // [rad] ±
    // Raakahaun askeleet. Tarkennus (Gauss–Newton) korjaa askeleen sisällä. Huom: 0.05 m /
    // 0.01 rad kesti Gazebo-lokilla jopa 520 ms / avainkehys, jolloin ROS-solmu jumittui ja
    // anturiviestejä hukkui (odometria katkesi, kartta hajosi; 2026-12-11).
    int loopEvery = 3;               // haku vain joka 3. avainkehyksellä (raakahaku ~30–80 ms)
    double loopLinearStep = 0.10;    // [m]
    double loopAngularStep = 0.02;   // [rad]
    int loopSubmapHalf = 15;         // ehdokkaan kartta: avainkehykset j ± 15
    double loopMinInliers = 0.8;
    // Kartan log-odds: osuma ja ohitus (säde kulkee solun läpi). Ks. buildMap.
    // Huom: lidarin kohina (2 cm) vie osan osumista seinän eteen. Kun osuma painoi
    // ohitusta enemmän (0.85 / −0.4) ja solu oli 5 cm, seinän eteen kasvoi varattuja
    // soluja: säteet olivat kartassa keskimäärin 5.9 cm liian lyhyitä, ja partikkelisuodin
    // ajautui (random22 5.7 cm, hairpin 19 cm rms). Vahvempi ohitus ja 2.5 cm solu:
    // harha −0.8 cm, tosiasennoin rakennetulla kartalla paikannus kuten tunnetulla
    // kartalla (2026-12-11). Ohitus < −1.3 alkaa syödä seiniin aukkoja.
    double mapHit = 0.85, mapMiss = -1.1;
    double mapResolution = 0.025;   // [m]
    double loopMinConditioning = 0.3;   // random22 0.43..0.61; hairpinin suora ~0.1 (degeneroitunut)
};

// Ruudukkokartta ROSin nav_msgs/OccupancyGrid-tapaan: cells[iy·width + ix], iy kasvaa y:n
// mukana (rivi 0 = pienin y), arvot −1 tuntematon, 0 vapaa, 100 varattu.
// Solu (ix, iy) kattaa [originX + ix·res, +res) × [originY + iy·res, +res).
struct GridMap {
    int width = 0, height = 0;
    double resolution = 0.05, originX = 0.0, originY = 0.0;
    std::vector<int8_t> cells;
};

class Slam {
public:
    explicit Slam(LidarSpec lidar = {}, SlamConfig config = {}, Pose2D initialPose = {})
        : lidar_(lidar), cfg_(config), initialPose_(initialPose)
    {
    }

    // Odometria: speed [m/s] taka-akselin nopeus, yawRate [rad/s] (gyro, bias poistettuna), dt [s].
    void addOdometry(double speed, double yawRate, double dt)
    {
        const double yawMid = odom_.yaw + 0.5 * yawRate * dt;  // keskipistesääntö
        odom_.x += speed * std::cos(yawMid) * dt;
        odom_.y += speed * std::sin(yawMid) * dt;
        odom_.yaw = wrapAngle(odom_.yaw + yawRate * dt);
        odomDistance_ += std::abs(speed) * dt;
    }

    // Palauttaa true, jos pyyhkäisystä tuli avainkehys.
    bool addScan(const LidarScan& scan)
    {
        if (graph_.size() > 0 && odomDistance_ < cfg_.keyframeDistance && std::abs(odom_.yaw) < cfg_.keyframeAngle)
            return false;
        Keyframe kf;
        kf.ranges = scan.ranges;
        kf.stamp = scan.stamp;
        kf.points = points(scan, cfg_.beamStride);
        if (kf.points.size() < 30) return false;  // liian vähän osumia sovitukseen

        if (graph_.size() == 0) {
            graph_.addNode(initialPose_);
        } else {
            const int prev = graph_.size() - 1;
            const Pose2D predicted = compose(graph_.node(prev), odom_);
            const LikelihoodField field(submapPoints(std::max(0, prev - cfg_.submapKeyframes + 1), prev),
                                        cfg_.fieldResolution);
            const double posStd = cfg_.odomPosStd + cfg_.odomPosStdPerMeter * odomDistance_;
            const double yawStd = cfg_.odomYawStd + cfg_.odomYawStdPerMeter * odomDistance_;
            // Priori ajoneuvon suunnassa: odometrian virhe on auton koordinaatistossa, mutta
            // tässä käytetään isotrooppista paikkavirhettä (yksinkertaisuus; ero pieni).
            const Eigen::Matrix3d priorInfo =
                Eigen::Vector3d(1 / (posStd * posStd), 1 / (posStd * posStd), 1 / (yawStd * yawStd)).asDiagonal();
            const MatchResult m = refine(field, kf.points, predicted, &predicted, priorInfo);
            const int node = graph_.addNode(m.pose);
            // Reunan informaatio maailman koordinaatistossa -> edellisen solmun koordinaatistoon:
            // suhteellisen asennon kovarianssi kiertyy R_prev:llä (yaw-komponentti ei muutu).
            Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
            const double c = std::cos(graph_.node(prev).yaw), s = std::sin(graph_.node(prev).yaw);
            R.topLeftCorner<2, 2>() << c, -s, s, c;
            const Eigen::Matrix3d info = R.transpose() * ((m.scanInformation * cfg_.informationScale) + priorInfo) * R;
            graph_.addEdge(prev, node, between(graph_.node(prev), m.pose), info);
            lastInliers_ = m.inlierFraction;
        }
        keyframes_.push_back(std::move(kf));
        odom_ = {};
        odomDistance_ = 0.0;
        tryLoopClosure(graph_.size() - 1);
        return true;
    }

    // Nykyinen arvio: viimeinen avainkehys ⊕ odometria sen jälkeen.
    Pose2D pose() const { return graph_.size() ? compose(graph_.node(graph_.size() - 1), odom_) : compose(initialPose_, odom_); }

    void optimize(int iterations = 20) { graph_.optimize(iterations); }

    int keyframes() const { return graph_.size(); }
    int loopClosures() const { return loopClosures_; }
    // Hyväksytyt silmukan sulkemiset diagnostiikkaan: (ehdokas, nykyinen, inlierit, ehtoluku).
    struct LoopInfo {
        int from, to;
        double inliers, conditioning;
    };
    const std::vector<LoopInfo>& loopLog() const { return loopLog_; }
    double lastInliers() const { return lastInliers_; }
    const Pose2D& keyframePose(int i) const { return graph_.node(i); }
    double keyframeStamp(int i) const { return keyframes_[i].stamp; }

    // Log-odds-ruudukko kaikista avainkehyksistä. Säde merkitsee solut vapaiksi
    // (Bresenham) ja päätepisteen varatuksi; ei osumaa (inf) = vapaa rangeMax:iin asti.
    // poses: avainkehysten asennot (diagnostiikka, esim. todelliset asennot: kartan
    // rasteroinnin virhe erikseen SLAMin asentovirheestä). Oletus: optimoidut asennot.
    // resolution <= 0: mapResolution.
    GridMap buildMap(double resolution = 0.0, const std::vector<Pose2D>* poses = nullptr) const
    {
        if (resolution <= 0.0) resolution = cfg_.mapResolution;
        auto poseOf = [&](int k) -> const Pose2D& { return poses ? (*poses)[k] : graph_.node(k); };
        const double hit = cfg_.mapHit, miss = cfg_.mapMiss;
        constexpr double clampLog = 5.0;  // log-odds
        double minX = 1e18, minY = 1e18, maxX = -1e18, maxY = -1e18;
        for (int k = 0; k < graph_.size(); ++k)
            for (const auto& p : keyframes_[k].points) {
                const Point2D q = transform(poseOf(k), p);
                minX = std::min(minX, q.x), maxX = std::max(maxX, q.x);
                minY = std::min(minY, q.y), maxY = std::max(maxY, q.y);
            }
        GridMap map;
        map.resolution = resolution;
        map.originX = std::floor((minX - 1.0) / resolution) * resolution;
        map.originY = std::floor((minY - 1.0) / resolution) * resolution;
        map.width = static_cast<int>(std::ceil((maxX + 1.0 - map.originX) / resolution));
        map.height = static_cast<int>(std::ceil((maxY + 1.0 - map.originY) / resolution));
        std::vector<float> logOdds(static_cast<size_t>(map.width) * map.height, 0.0f);
        auto cell = [&](double x, double y, int& ix, int& iy) {
            ix = static_cast<int>(std::floor((x - map.originX) / resolution));
            iy = static_cast<int>(std::floor((y - map.originY) / resolution));
            return ix >= 0 && iy >= 0 && ix < map.width && iy < map.height;
        };
        auto add = [&](int ix, int iy, double value) {
            float& l = logOdds[static_cast<size_t>(iy) * map.width + ix];
            l = static_cast<float>(std::clamp(l + value, -clampLog, clampLog));
        };
        for (int k = 0; k < graph_.size(); ++k) {
            const Pose2D& pose = poseOf(k);
            const Point2D origin = transform(pose, {lidar_.mountOffset, 0.0});
            int ox, oy;
            if (!cell(origin.x, origin.y, ox, oy)) continue;
            for (int i = 0; i < lidar_.beams; ++i) {
                const double r = keyframes_[k].ranges[i];
                if (std::isfinite(r) && r < lidar_.rangeMin) continue;
                const bool isHit = std::isfinite(r) && r < lidar_.rangeMax;
                const double range = isHit ? r : lidar_.rangeMax;
                const double a = pose.yaw + lidar_.angle(i);
                int ex, ey;
                const bool endInside = cell(origin.x + range * std::cos(a), origin.y + range * std::sin(a), ex, ey);
                // Bresenham soluista (ox, oy) -> (ex, ey); päätepiste ei vapaa.
                int x = ox, y = oy;
                const int dx = std::abs(ex - ox), dy = -std::abs(ey - oy);
                const int sx = ox < ex ? 1 : -1, sy = oy < ey ? 1 : -1;
                int err = dx + dy;
                while (!(x == ex && y == ey)) {
                    if (x < 0 || y < 0 || x >= map.width || y >= map.height) break;
                    add(x, y, miss);
                    const int e2 = 2 * err;
                    if (e2 >= dy) err += dy, x += sx;
                    if (e2 <= dx) err += dx, y += sy;
                }
                if (isHit && endInside) add(ex, ey, hit);
            }
        }
        map.cells.resize(logOdds.size());
        for (size_t i = 0; i < logOdds.size(); ++i) {
            // map_serverin kynnykset: p > 0.65 varattu (log-odds > 0.62), p < 0.196 vapaa (< −1.41).
            map.cells[i] = logOdds[i] > 0.62f ? 100 : (logOdds[i] < -1.41f ? 0 : -1);
        }
        return map;
    }

private:
    struct Keyframe {
        double stamp = 0.0;
        std::vector<double> ranges;   // koko pyyhkäisy (kartan rakennukseen)
        std::vector<Point2D> points;  // harvennetut osumat auton koordinaatistossa (sovitukseen)
    };

    std::vector<Point2D> points(const LidarScan& scan, int stride) const
    {
        std::vector<Point2D> out;
        for (int i = 0; i < lidar_.beams; i += stride) {
            const double r = scan.ranges[i];
            if (!std::isfinite(r) || r < lidar_.rangeMin || r >= lidar_.rangeMax) continue;
            const double a = lidar_.angle(i);
            out.push_back({lidar_.mountOffset + r * std::cos(a), r * std::sin(a)});
        }
        return out;
    }

    // Avainkehysten first..last osumat maailmassa (nykyisillä asennoilla).
    std::vector<Point2D> submapPoints(int first, int last) const
    {
        std::vector<Point2D> out;
        for (int k = std::max(0, first); k <= std::min(last, graph_.size() - 1); ++k)
            for (const auto& p : keyframes_[k].points) out.push_back(transform(graph_.node(k), p));
        return out;
    }

    void tryLoopClosure(int current)
    {
        if (current % cfg_.loopEvery != 0) return;
        const Pose2D& now = graph_.node(current);
        int candidate = -1;
        double bestDistance = cfg_.loopSearchRadius;
        for (int j = 0; j <= current - cfg_.loopMinSeparation; ++j) {
            const double d = std::hypot(graph_.node(j).x - now.x, graph_.node(j).y - now.y);
            if (d < bestDistance) bestDistance = d, candidate = j;
        }
        if (candidate < 0) return;
        const LikelihoodField field(submapPoints(candidate - cfg_.loopSubmapHalf, candidate + cfg_.loopSubmapHalf),
                                    cfg_.fieldResolution);
        const MatchResult m = search(field, keyframes_[current].points, now, cfg_.loopWindow, cfg_.loopAngularWindow,
                                     cfg_.loopLinearStep, cfg_.loopAngularStep);
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eig(m.scanInformation.topLeftCorner<2, 2>());
        const double conditioning = eig.eigenvalues()[0] / std::max(eig.eigenvalues()[1], 1e-12);
        if (m.inlierFraction < cfg_.loopMinInliers || conditioning < cfg_.loopMinConditioning) return;
        // Informaatio pyyhkäisystä (anisotrooppinen): pitkällä suoralla ajosuuntainen paikka
        // on huonosti rajoitettu, ja raakahaun tulos siinä suunnassa on mielivaltainen.
        // Kiinteä isotrooppinen informaatio veti hiusneularadalla kartan 0.66 m vinoon
        // (lähtö suoralla, 2026-12-11). Kehyksen kierto kuten peräkkäisillä reunoilla.
        Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
        const double c = std::cos(graph_.node(candidate).yaw), s = std::sin(graph_.node(candidate).yaw);
        R.topLeftCorner<2, 2>() << c, -s, s, c;
        const Eigen::Matrix3d info = R.transpose() * (m.scanInformation * cfg_.informationScale) * R;
        graph_.addEdge(candidate, current, between(graph_.node(candidate), m.pose), info, true);
        ++loopClosures_;
        loopLog_.push_back({candidate, current, m.inlierFraction, conditioning});
        graph_.optimize(10);
    }

    LidarSpec lidar_;
    SlamConfig cfg_;
    Pose2D initialPose_;
    PoseGraph graph_;
    std::vector<Keyframe> keyframes_;
    Pose2D odom_;              // odometria viimeisestä avainkehyksestä, sen koordinaatistossa
    double odomDistance_ = 0.0;
    int loopClosures_ = 0;
    std::vector<LoopInfo> loopLog_;
    double lastInliers_ = 0.0;
};

// ROSin map_server-muoto: <nimi>.yaml + <nimi>.pgm (trinary: vapaa 254, varattu 0,
// tuntematon 205). PGM:n rivi 0 on YLIN rivi (suurin y), joten rivit käännetään.
inline bool writeMapServer(const GridMap& map, const std::string& yamlPath)
{
    std::string pgmPath = yamlPath;
    const auto dot = pgmPath.rfind('.');
    pgmPath = (dot == std::string::npos ? pgmPath : pgmPath.substr(0, dot)) + ".pgm";
    std::ofstream pgm(pgmPath, std::ios::binary);
    if (!pgm) return false;
    pgm << "P5\n" << map.width << ' ' << map.height << "\n255\n";
    for (int iy = map.height - 1; iy >= 0; --iy)
        for (int ix = 0; ix < map.width; ++ix) {
            const int8_t v = map.cells[static_cast<size_t>(iy) * map.width + ix];
            pgm.put(static_cast<char>(v < 0 ? 205 : (v >= 50 ? 0 : 254)));
        }
    std::ofstream yaml(yamlPath);
    if (!yaml) return false;
    const auto slash = pgmPath.rfind('/');
    yaml << "image: " << (slash == std::string::npos ? pgmPath : pgmPath.substr(slash + 1)) << '\n'
         << "mode: trinary\nresolution: " << map.resolution << '\n'
         << "origin: [" << map.originX << ", " << map.originY << ", 0.0]\n"
         << "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n";
    return static_cast<bool>(yaml);
}
