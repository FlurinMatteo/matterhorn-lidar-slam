#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <unordered_map>
#include <vector>

namespace matterhorn::slam {

struct Point3D {
    float x;
    float y;
    float z;
    float intensity;
};

struct VoxelKey {
    int32_t vx;
    int32_t vy;
    int32_t vz;

    bool operator==(const VoxelKey& other) const noexcept {
        return vx == other.vx && vy == other.vy && vz == other.vz;
    }
};

struct VoxelKeyHash {
    std::size_t operator()(const VoxelKey& k) const noexcept {
        const uint64_t h1 = static_cast<uint64_t>(k.vx) * 73856093ULL;
        const uint64_t h2 = static_cast<uint64_t>(k.vy) * 19349663ULL;
        const uint64_t h3 = static_cast<uint64_t>(k.vz) * 83492791ULL;
        return static_cast<std::size_t>(h1 ^ h2 ^ h3);
    }
};

class AlpineVoxelFilter {
public:
    explicit AlpineVoxelFilter(float leaf_size_m) noexcept
        : inv_leaf_size_(1.0f / leaf_size_m) {}

    [[nodiscard]] std::vector<Point3D> downsample(const std::vector<Point3D>& cloud) const {
        struct Accumulator {
            double sum_x = 0.0;
            double sum_y = 0.0;
            double sum_z = 0.0;
            double sum_i = 0.0;
            uint32_t count = 0;
        };

        std::unordered_map<VoxelKey, Accumulator, VoxelKeyHash> grid;
        grid.reserve(cloud.size() / 2);

        for (const auto& pt : cloud) {
            if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
                continue;
            }
            const VoxelKey key{
                static_cast<int32_t>(std::floor(pt.x * inv_leaf_size_)),
                static_cast<int32_t>(std::floor(pt.y * inv_leaf_size_)),
                static_cast<int32_t>(std::floor(pt.z * inv_leaf_size_))
            };
            auto& acc = grid[key];
            acc.sum_x += pt.x;
            acc.sum_y += pt.y;
            acc.sum_z += pt.z;
            acc.sum_i += pt.intensity;
            ++acc.count;
        }

        std::vector<Point3D> filtered;
        filtered.reserve(grid.size());
        for (const auto& [_, acc] : grid) {
            const double inv_n = 1.0 / static_cast<double>(acc.count);
            filtered.push_back(Point3D{
                static_cast<float>(acc.sum_x * inv_n),
                static_cast<float>(acc.sum_y * inv_n),
                static_cast<float>(acc.sum_z * inv_n),
                static_cast<float>(acc.sum_i * inv_n)
            });
        }
        return filtered;
    }

private:
    float inv_leaf_size_;
};

} // namespace matterhorn::slam

int main() {
    std::vector<matterhorn::slam::Point3D> raw_scan = {
        {12.41f, -3.10f, 4.82f, 0.91f},
        {12.43f, -3.12f, 4.80f, 0.89f},
        {45.02f,  7.74f, 1.62f, 0.95f},
    };

    matterhorn::slam::AlpineVoxelFilter filter(0.15f);
    const auto downsampled = filter.downsample(raw_scan);

    std::cout << "[matterhorn-lidar-slam] Downsampled cloud size: "
              << downsampled.size() << " voxels\n";
    return 0;
}
