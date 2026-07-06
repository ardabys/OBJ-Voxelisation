#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Polygon_mesh_processing/IO/polygon_mesh_io.h>
#include <CGAL/Polygon_mesh_processing/triangulate_faces.h>
#include <CGAL/Side_of_triangle_mesh.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/AABB_face_graph_triangle_primitive.h>
#include <CGAL/AABB_traits.h>
#include <CGAL/AABB_tree.h>
#include <CGAL/boost/graph/helpers.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <vector>

namespace PMP = CGAL::Polygon_mesh_processing;

using Kernel = CGAL::Exact_predicates_inexact_constructions_kernel;
using Point = Kernel::Point_3;
using Mesh = CGAL::Surface_mesh<Point>;
using Primitive = CGAL::AABB_face_graph_triangle_primitive<Mesh>;
using Traits = CGAL::AABB_traits<Kernel, Primitive>;
using Tree = CGAL::AABB_tree<Traits>;
using InsideTester = CGAL::Side_of_triangle_mesh<Mesh, Kernel>;

struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

struct Bounds {
    Vec3 min;
    Vec3 max;
};

struct GridIndex {
    int x = 0;
    int y = 0;
    int z = 0;
};

struct GridShape {
    int nx = 0;
    int ny = 0;
    int nz = 0;
};

struct Color {
    int r = 255;
    int g = 255;
    int b = 255;
};

struct Options {
    std::filesystem::path input_obj;
    std::filesystem::path output_obj;
    double voxel_size = 1.0;
    std::string mode = "surface";
    std::string half = "none";
    bool include_other_half = false;
    bool write_colored_ply = false;
    bool write_split_objs = false;
    bool cover_mode = false;
    std::filesystem::path ply_output;
    double transition_width = 0.0;
    std::string palette = "cyan";
    int padding_voxels = 1;
    std::size_t max_cells = 12'000'000;
};

struct GridIndexHash {
    std::size_t operator()(const GridIndex& idx) const noexcept {
        const auto hx = static_cast<std::size_t>(idx.x) * 73856093u;
        const auto hy = static_cast<std::size_t>(idx.y) * 19349663u;
        const auto hz = static_cast<std::size_t>(idx.z) * 83492791u;
        return hx ^ hy ^ hz;
    }
};

bool operator==(const GridIndex& a, const GridIndex& b) {
    return a.x == b.x && a.y == b.y && a.z == b.z;
}

void print_usage(const char* executable) {
    std::cerr
        << "Usage:\n"
        << "  " << executable << " input.obj output.obj --voxel-size <size> [--mode surface|solid]\n\n"
        << "  " << executable << " --input input.obj --output output.obj --voxel-size <size>\n\n"
        << "Options:\n"
        << "  --input <path>          Input OBJ path. Can also be the first positional argument.\n"
        << "  --output <path>         Output OBJ path. Can also be the second positional argument.\n"
        << "  --voxel-size <number>   Edge length of each voxel in model units.\n"
        << "  --mode surface|solid    Surface shell or filled solid. Default: surface.\n"
        << "  --half <selector>       Keep one half: x-min, x-max, y-min, y-max, z-min, z-max.\n"
        << "  --include-other-half    Also export the opposite half as the original mesh.\n"
        << "  --write-colored-ply     Write a MeshLab-friendly colored PLY beside the OBJ.\n"
        << "  --ply-output <path>     Explicit colored PLY output path.\n"
        << "  --write-split-objs      Write separate OBJ files for voxel and original halves.\n"
        << "  --cover-mode            Preset: split OBJs + colored PLY + other half mesh.\n"
        << "  --transition-width <n>  Gradual mixed band width around the split plane.\n"
        << "  --palette <name>        Voxel PLY colors: cyan, viridis, inferno, sunset, ice, heat, grayscale.\n"
        << "  --padding <number>      Empty border around mesh in voxel units. Default: 1.\n"
        << "  --max-cells <number>    Safety cap for grid cells. Default: 12000000.\n";
}

double parse_positive_double(const std::string& text, const std::string& option_name) {
    char* end = nullptr;
    const double value = std::strtod(text.c_str(), &end);
    if (end == text.c_str() || *end != '\0' || !std::isfinite(value) || value <= 0.0) {
        throw std::runtime_error(option_name + " must be a positive number.");
    }
    return value;
}

int parse_non_negative_int(const std::string& text, const std::string& option_name) {
    char* end = nullptr;
    const long value = std::strtol(text.c_str(), &end, 10);
    if (end == text.c_str() || *end != '\0' || value < 0 || value > std::numeric_limits<int>::max()) {
        throw std::runtime_error(option_name + " must be a non-negative integer.");
    }
    return static_cast<int>(value);
}

std::size_t parse_positive_size(const std::string& text, const std::string& option_name) {
    char* end = nullptr;
    const unsigned long long value = std::strtoull(text.c_str(), &end, 10);
    if (end == text.c_str() || *end != '\0' || value == 0) {
        throw std::runtime_error(option_name + " must be a positive integer.");
    }
    return static_cast<std::size_t>(value);
}

Options parse_args(int argc, char** argv) {
    Options options;
    std::vector<std::string> positional;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto require_value = [&](const std::string& option) -> std::string {
            if (i + 1 >= argc) {
                throw std::runtime_error(option + " requires a value.");
            }
            return argv[++i];
        };

        if (arg == "--input") {
            options.input_obj = require_value(arg);
        } else if (arg == "--output") {
            options.output_obj = require_value(arg);
        } else if (arg == "--voxel-size") {
            options.voxel_size = parse_positive_double(require_value(arg), arg);
        } else if (arg == "--mode") {
            options.mode = require_value(arg);
            if (options.mode != "surface" && options.mode != "solid") {
                throw std::runtime_error("--mode must be either surface or solid.");
            }
        } else if (arg == "--half") {
            options.half = require_value(arg);
            if (
                options.half != "none" &&
                options.half != "x-min" && options.half != "x-max" &&
                options.half != "y-min" && options.half != "y-max" &&
                options.half != "z-min" && options.half != "z-max"
            ) {
                throw std::runtime_error("--half must be one of: none, x-min, x-max, y-min, y-max, z-min, z-max.");
            }
        } else if (arg == "--include-other-half") {
            options.include_other_half = true;
        } else if (arg == "--write-colored-ply") {
            options.write_colored_ply = true;
        } else if (arg == "--ply-output") {
            options.ply_output = require_value(arg);
            options.write_colored_ply = true;
        } else if (arg == "--write-split-objs") {
            options.write_split_objs = true;
        } else if (arg == "--cover-mode") {
            options.cover_mode = true;
        } else if (arg == "--transition-width") {
            options.transition_width = parse_positive_double(require_value(arg), arg);
        } else if (arg == "--palette") {
            options.palette = require_value(arg);
            if (
                options.palette != "cyan" &&
                options.palette != "viridis" &&
                options.palette != "inferno" &&
                options.palette != "sunset" &&
                options.palette != "ice" &&
                options.palette != "heat" &&
                options.palette != "grayscale"
            ) {
                throw std::runtime_error(
                    "--palette must be one of: cyan, viridis, inferno, sunset, ice, heat, grayscale."
                );
            }
        } else if (arg == "--padding") {
            options.padding_voxels = parse_non_negative_int(require_value(arg), arg);
        } else if (arg == "--max-cells") {
            options.max_cells = parse_positive_size(require_value(arg), arg);
        } else if (arg == "--help" || arg == "-h") {
            print_usage(argv[0]);
            std::exit(0);
        } else if (!arg.empty() && arg[0] == '-') {
            throw std::runtime_error("Unknown argument: " + arg);
        } else {
            positional.push_back(arg);
        }
    }

    if (options.input_obj.empty() && !positional.empty()) {
        options.input_obj = positional[0];
    }
    if (options.output_obj.empty() && positional.size() > 1) {
        options.output_obj = positional[1];
    }
    if (positional.size() > 2) {
        throw std::runtime_error("Too many positional arguments.");
    }
    if (options.input_obj.empty() || options.output_obj.empty()) {
        print_usage(argv[0]);
        throw std::runtime_error("Missing input/output paths.");
    }
    if (options.cover_mode) {
        if (options.half == "none") {
            options.half = "x-max";
        }
        options.include_other_half = true;
        options.write_colored_ply = true;
        options.write_split_objs = true;
    }

    return options;
}

Bounds mesh_bounds(const Mesh& mesh) {
    Bounds bounds;
    bounds.min = {
        std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::infinity()
    };
    bounds.max = {
        -std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity()
    };

    for (const auto vertex : mesh.vertices()) {
        const Point& p = mesh.point(vertex);
        bounds.min.x = std::min(bounds.min.x, p.x());
        bounds.min.y = std::min(bounds.min.y, p.y());
        bounds.min.z = std::min(bounds.min.z, p.z());
        bounds.max.x = std::max(bounds.max.x, p.x());
        bounds.max.y = std::max(bounds.max.y, p.y());
        bounds.max.z = std::max(bounds.max.z, p.z());
    }

    return bounds;
}

Bounds padded_bounds(Bounds bounds, double voxel_size, int padding_voxels) {
    const double padding = voxel_size * static_cast<double>(padding_voxels);
    bounds.min.x -= padding;
    bounds.min.y -= padding;
    bounds.min.z -= padding;
    bounds.max.x += padding;
    bounds.max.y += padding;
    bounds.max.z += padding;
    return bounds;
}

int axis_cell_count(double min_value, double max_value, double voxel_size) {
    return std::max(1, static_cast<int>(std::ceil((max_value - min_value) / voxel_size)));
}

GridShape grid_shape(const Bounds& bounds, double voxel_size) {
    return {
        axis_cell_count(bounds.min.x, bounds.max.x, voxel_size),
        axis_cell_count(bounds.min.y, bounds.max.y, voxel_size),
        axis_cell_count(bounds.min.z, bounds.max.z, voxel_size)
    };
}

Point cell_center(const Bounds& bounds, const GridIndex& idx, double voxel_size) {
    return {
        bounds.min.x + (static_cast<double>(idx.x) + 0.5) * voxel_size,
        bounds.min.y + (static_cast<double>(idx.y) + 0.5) * voxel_size,
        bounds.min.z + (static_cast<double>(idx.z) + 0.5) * voxel_size
    };
}

double midpoint(double min_value, double max_value) {
    return min_value + 0.5 * (max_value - min_value);
}

std::string opposite_half(const std::string& half);

double smoothstep(double t) {
    t = std::clamp(t, 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

double deterministic_noise(double x, double y, double z) {
    const double value = std::sin((x * 12.9898) + (y * 78.233) + (z * 37.719)) * 43758.5453;
    return value - std::floor(value);
}

double selected_side_distance(const Point& point, const Bounds& model_bounds, const std::string& half) {
    if (half == "x-min") {
        return midpoint(model_bounds.min.x, model_bounds.max.x) - point.x();
    }
    if (half == "x-max") {
        return point.x() - midpoint(model_bounds.min.x, model_bounds.max.x);
    }
    if (half == "y-min") {
        return midpoint(model_bounds.min.y, model_bounds.max.y) - point.y();
    }
    if (half == "y-max") {
        return point.y() - midpoint(model_bounds.min.y, model_bounds.max.y);
    }
    if (half == "z-min") {
        return midpoint(model_bounds.min.z, model_bounds.max.z) - point.z();
    }
    if (half == "z-max") {
        return point.z() - midpoint(model_bounds.min.z, model_bounds.max.z);
    }

    return std::numeric_limits<double>::infinity();
}

bool keep_cell_for_half(const Point& center, const Bounds& model_bounds, const std::string& half) {
    if (half == "none") {
        return true;
    }

    if (half == "x-min") {
        return center.x() <= midpoint(model_bounds.min.x, model_bounds.max.x);
    }
    if (half == "x-max") {
        return center.x() >= midpoint(model_bounds.min.x, model_bounds.max.x);
    }
    if (half == "y-min") {
        return center.y() <= midpoint(model_bounds.min.y, model_bounds.max.y);
    }
    if (half == "y-max") {
        return center.y() >= midpoint(model_bounds.min.y, model_bounds.max.y);
    }
    if (half == "z-min") {
        return center.z() <= midpoint(model_bounds.min.z, model_bounds.max.z);
    }
    if (half == "z-max") {
        return center.z() >= midpoint(model_bounds.min.z, model_bounds.max.z);
    }

    return true;
}

bool keep_voxel_for_transition(
    const Point& center,
    const Bounds& model_bounds,
    const std::string& half,
    double transition_width
) {
    if (half == "none" || transition_width <= 0.0) {
        return keep_cell_for_half(center, model_bounds, half);
    }

    const double distance = selected_side_distance(center, model_bounds, half);
    if (distance < 0.0) {
        return false;
    }
    if (distance >= transition_width) {
        return true;
    }

    const double probability = smoothstep(distance / transition_width);
    const double noise = deterministic_noise(center.x(), center.y(), center.z());
    return noise <= probability;
}

bool keep_original_face_for_transition(
    const Point& centroid,
    const Bounds& model_bounds,
    const std::string& selected_half,
    double transition_width
) {
    const std::string other_half = opposite_half(selected_half);
    if (other_half == "none") {
        return false;
    }

    if (transition_width <= 0.0) {
        return keep_cell_for_half(centroid, model_bounds, other_half);
    }

    const double distance = selected_side_distance(centroid, model_bounds, selected_half);
    if (distance < 0.0) {
        return true;
    }
    if (distance >= transition_width) {
        return false;
    }

    const double probability = 1.0 - smoothstep(distance / transition_width);
    const double noise = deterministic_noise(centroid.x(), centroid.y(), centroid.z());
    return noise <= probability;
}

std::string opposite_half(const std::string& half) {
    if (half == "x-min") {
        return "x-max";
    }
    if (half == "x-max") {
        return "x-min";
    }
    if (half == "y-min") {
        return "y-max";
    }
    if (half == "y-max") {
        return "y-min";
    }
    if (half == "z-min") {
        return "z-max";
    }
    if (half == "z-max") {
        return "z-min";
    }

    return "none";
}

std::vector<GridIndex> voxelize_surface(
    const Tree& tree,
    const Bounds& bounds,
    const Bounds& model_bounds,
    const GridShape& shape,
    double voxel_size,
    const std::string& half,
    double transition_width
) {
    std::vector<GridIndex> occupied;
    occupied.reserve(static_cast<std::size_t>(shape.nx) * shape.ny);

    // Half of the voxel diagonal: any cell whose center is within this distance
    // from the mesh surface is intersected or visually adjacent to the surface.
    const double threshold = 0.5 * std::sqrt(3.0) * voxel_size;
    const double threshold_squared = threshold * threshold;

    for (int z = 0; z < shape.nz; ++z) {
        for (int y = 0; y < shape.ny; ++y) {
            for (int x = 0; x < shape.nx; ++x) {
                const GridIndex idx{x, y, z};
                const Point center = cell_center(bounds, idx, voxel_size);
                if (
                    keep_voxel_for_transition(center, model_bounds, half, transition_width) &&
                    tree.squared_distance(center) <= threshold_squared
                ) {
                    occupied.push_back(idx);
                }
            }
        }
    }

    return occupied;
}

std::vector<GridIndex> voxelize_solid(
    const Mesh& mesh,
    const Bounds& bounds,
    const Bounds& model_bounds,
    const GridShape& shape,
    double voxel_size,
    const std::string& half,
    double transition_width
) {
    InsideTester inside(mesh);
    std::vector<GridIndex> occupied;
    occupied.reserve(static_cast<std::size_t>(shape.nx) * shape.ny * shape.nz / 4);

    for (int z = 0; z < shape.nz; ++z) {
        for (int y = 0; y < shape.ny; ++y) {
            for (int x = 0; x < shape.nx; ++x) {
                const GridIndex idx{x, y, z};
                const Point center = cell_center(bounds, idx, voxel_size);
                if (!keep_voxel_for_transition(center, model_bounds, half, transition_width)) {
                    continue;
                }

                const auto side = inside(center);
                if (side == CGAL::ON_BOUNDED_SIDE || side == CGAL::ON_BOUNDARY) {
                    occupied.push_back(idx);
                }
            }
        }
    }

    return occupied;
}

Vec3 cell_min_corner(const Bounds& bounds, const GridIndex& idx, double voxel_size) {
    return {
        bounds.min.x + static_cast<double>(idx.x) * voxel_size,
        bounds.min.y + static_cast<double>(idx.y) * voxel_size,
        bounds.min.z + static_cast<double>(idx.z) * voxel_size
    };
}

std::filesystem::path path_with_suffix(
    const std::filesystem::path& path,
    const std::string& suffix,
    const std::string& extension
) {
    const std::filesystem::path parent = path.parent_path();
    const std::string stem = path.stem().string();
    return parent / (stem + suffix + extension);
}

Color lerp_color(const Color& a, const Color& b, double t) {
    t = std::clamp(t, 0.0, 1.0);
    const auto lerp_channel = [t](int ca, int cb) {
        return static_cast<int>(std::round(static_cast<double>(ca) + (static_cast<double>(cb - ca) * t)));
    };
    return {
        lerp_channel(a.r, b.r),
        lerp_channel(a.g, b.g),
        lerp_channel(a.b, b.b)
    };
}

Color three_stop_palette(double t, const Color& low, const Color& mid, const Color& high) {
    if (t < 0.5) {
        return lerp_color(low, mid, t * 2.0);
    }
    return lerp_color(mid, high, (t - 0.5) * 2.0);
}

Color height_color(double z, const Bounds& model_bounds, const std::string& palette) {
    const double height = std::max(1e-9, model_bounds.max.z - model_bounds.min.z);
    const double t = std::clamp((z - model_bounds.min.z) / height, 0.0, 1.0);

    if (palette == "viridis") {
        return three_stop_palette(t, {68, 1, 84}, {33, 145, 140}, {253, 231, 37});
    }
    if (palette == "inferno") {
        return three_stop_palette(t, {0, 0, 4}, {187, 55, 84}, {252, 255, 164});
    }
    if (palette == "sunset") {
        return three_stop_palette(t, {45, 27, 105}, {232, 74, 95}, {255, 210, 92});
    }
    if (palette == "ice") {
        return three_stop_palette(t, {8, 28, 72}, {0, 190, 255}, {235, 255, 255});
    }
    if (palette == "heat") {
        return three_stop_palette(t, {35, 0, 0}, {220, 45, 0}, {255, 235, 120});
    }
    if (palette == "grayscale") {
        return three_stop_palette(t, {50, 50, 55}, {150, 150, 155}, {245, 245, 245});
    }

    return three_stop_palette(t, {20, 35, 120}, {0, 210, 230}, {255, 185, 60});
}

std::array<Vec3, 8> cube_vertices(const Vec3& p, double s) {
    return {{
        {p.x, p.y, p.z},
        {p.x + s, p.y, p.z},
        {p.x + s, p.y + s, p.z},
        {p.x, p.y + s, p.z},
        {p.x, p.y, p.z + s},
        {p.x + s, p.y, p.z + s},
        {p.x + s, p.y + s, p.z + s},
        {p.x, p.y + s, p.z + s}
    }};
}

void write_cube_vertices(std::ofstream& out, const Vec3& p, double s) {
    out << "v " << p.x << ' ' << p.y << ' ' << p.z << '\n';
    out << "v " << p.x + s << ' ' << p.y << ' ' << p.z << '\n';
    out << "v " << p.x + s << ' ' << p.y + s << ' ' << p.z << '\n';
    out << "v " << p.x << ' ' << p.y + s << ' ' << p.z << '\n';
    out << "v " << p.x << ' ' << p.y << ' ' << p.z + s << '\n';
    out << "v " << p.x + s << ' ' << p.y << ' ' << p.z + s << '\n';
    out << "v " << p.x + s << ' ' << p.y + s << ' ' << p.z + s << '\n';
    out << "v " << p.x << ' ' << p.y + s << ' ' << p.z + s << '\n';
}

bool is_occupied(
    const std::unordered_set<GridIndex, GridIndexHash>& occupied,
    int x,
    int y,
    int z
) {
    return occupied.find(GridIndex{x, y, z}) != occupied.end();
}

Point face_centroid(const Mesh& mesh, Mesh::Face_index face) {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    int count = 0;

    for (const auto vertex : vertices_around_face(mesh.halfedge(face), mesh)) {
        const Point& point = mesh.point(vertex);
        x += point.x();
        y += point.y();
        z += point.z();
        ++count;
    }

    if (count == 0) {
        return Point(0.0, 0.0, 0.0);
    }

    const double inv_count = 1.0 / static_cast<double>(count);
    return Point(x * inv_count, y * inv_count, z * inv_count);
}

std::size_t write_original_half_mesh_obj(
    std::ofstream& out,
    const Mesh& mesh,
    const Bounds& model_bounds,
    const std::string& selected_half,
    std::size_t vertex_base,
    double transition_width
) {
    const std::string other_half = opposite_half(selected_half);
    if (other_half == "none") {
        return vertex_base;
    }

    std::map<Mesh::Vertex_index, std::size_t> vertex_indices;
    out << "\no original_other_half_" << other_half << '\n';

    for (const auto face : mesh.faces()) {
        const Point centroid = face_centroid(mesh, face);
        if (!keep_original_face_for_transition(centroid, model_bounds, selected_half, transition_width)) {
            continue;
        }

        std::vector<std::size_t> face_indices;
        for (const auto vertex : vertices_around_face(mesh.halfedge(face), mesh)) {
            auto found = vertex_indices.find(vertex);
            if (found == vertex_indices.end()) {
                const Point& point = mesh.point(vertex);
                out << "v " << point.x() << ' ' << point.y() << ' ' << point.z() << '\n';
                found = vertex_indices.emplace(vertex, vertex_base++).first;
            }
            face_indices.push_back(found->second);
        }

        if (face_indices.size() >= 3) {
            out << "f";
            for (const std::size_t index : face_indices) {
                out << ' ' << index;
            }
            out << '\n';
        }
    }

    return vertex_base;
}

void write_original_half_obj_file(
    const std::filesystem::path& output,
    const Mesh& mesh,
    const Bounds& model_bounds,
    const std::string& selected_half,
    double transition_width
) {
    if (!output.parent_path().empty()) {
        std::filesystem::create_directories(output.parent_path());
    }

    std::ofstream out(output);
    if (!out) {
        throw std::runtime_error("Could not open output file: " + output.string());
    }

    out << "# Original non-voxelized opposite half generated by CGAL OBJ Voxelizer\n";
    write_original_half_mesh_obj(out, mesh, model_bounds, selected_half, 1, transition_width);
}

std::vector<std::array<int, 4>> exterior_cube_faces(
    const std::unordered_set<GridIndex, GridIndexHash>& occupied,
    const GridIndex& voxel
) {
    std::vector<std::array<int, 4>> cube_faces;
    cube_faces.reserve(6);

    if (!is_occupied(occupied, voxel.x, voxel.y, voxel.z - 1)) {
        cube_faces.push_back({{0, 3, 2, 1}});
    }
    if (!is_occupied(occupied, voxel.x, voxel.y, voxel.z + 1)) {
        cube_faces.push_back({{4, 5, 6, 7}});
    }
    if (!is_occupied(occupied, voxel.x, voxel.y - 1, voxel.z)) {
        cube_faces.push_back({{0, 1, 5, 4}});
    }
    if (!is_occupied(occupied, voxel.x, voxel.y + 1, voxel.z)) {
        cube_faces.push_back({{3, 7, 6, 2}});
    }
    if (!is_occupied(occupied, voxel.x - 1, voxel.y, voxel.z)) {
        cube_faces.push_back({{0, 4, 7, 3}});
    }
    if (!is_occupied(occupied, voxel.x + 1, voxel.y, voxel.z)) {
        cube_faces.push_back({{1, 2, 6, 5}});
    }

    return cube_faces;
}

void write_colored_voxel_ply(
    const std::filesystem::path& output,
    const std::vector<GridIndex>& voxels,
    const Bounds& bounds,
    const Bounds& model_bounds,
    double voxel_size,
    const std::string& palette
) {
    if (!output.parent_path().empty()) {
        std::filesystem::create_directories(output.parent_path());
    }

    std::unordered_set<GridIndex, GridIndexHash> occupied;
    occupied.reserve(voxels.size() * 2);
    for (const auto& voxel : voxels) {
        occupied.insert(voxel);
    }

    std::size_t face_count = 0;
    std::vector<GridIndex> visible_voxels;
    visible_voxels.reserve(voxels.size());
    for (const auto& voxel : voxels) {
        const auto faces = exterior_cube_faces(occupied, voxel);
        if (!faces.empty()) {
            visible_voxels.push_back(voxel);
            face_count += faces.size();
        }
    }

    std::ofstream out(output);
    if (!out) {
        throw std::runtime_error("Could not open output file: " + output.string());
    }

    out << "ply\n";
    out << "format ascii 1.0\n";
    out << "comment Colored voxel mesh generated by CGAL OBJ Voxelizer\n";
    out << "element vertex " << visible_voxels.size() * 8 << '\n';
    out << "property float x\n";
    out << "property float y\n";
    out << "property float z\n";
    out << "property uchar red\n";
    out << "property uchar green\n";
    out << "property uchar blue\n";
    out << "element face " << face_count << '\n';
    out << "property list uchar int vertex_indices\n";
    out << "end_header\n";

    for (const auto& voxel : visible_voxels) {
        const Vec3 p = cell_min_corner(bounds, voxel, voxel_size);
        const auto vertices = cube_vertices(p, voxel_size);
        const Point center = cell_center(bounds, voxel, voxel_size);
        const Color color = height_color(center.z(), model_bounds, palette);

        for (const auto& vertex : vertices) {
            out << vertex.x << ' ' << vertex.y << ' ' << vertex.z << ' '
                << color.r << ' ' << color.g << ' ' << color.b << '\n';
        }
    }

    std::size_t vertex_base = 0;
    for (const auto& voxel : visible_voxels) {
        for (const auto& face : exterior_cube_faces(occupied, voxel)) {
            out << "4 "
                << vertex_base + static_cast<std::size_t>(face[0]) << ' '
                << vertex_base + static_cast<std::size_t>(face[1]) << ' '
                << vertex_base + static_cast<std::size_t>(face[2]) << ' '
                << vertex_base + static_cast<std::size_t>(face[3]) << '\n';
        }
        vertex_base += 8;
    }
}

void write_voxel_obj(
    const std::filesystem::path& output,
    const std::vector<GridIndex>& voxels,
    const Bounds& bounds,
    double voxel_size,
    const Mesh* original_other_half = nullptr,
    const Bounds* model_bounds = nullptr,
    const std::string& selected_half = "none",
    double transition_width = 0.0
) {
    if (!output.parent_path().empty()) {
        std::filesystem::create_directories(output.parent_path());
    }

    std::ofstream out(output);
    if (!out) {
        throw std::runtime_error("Could not open output file: " + output.string());
    }

    std::unordered_set<GridIndex, GridIndexHash> occupied;
    occupied.reserve(voxels.size() * 2);
    for (const auto& voxel : voxels) {
        occupied.insert(voxel);
    }

    out << "# Voxelized OBJ generated by CGAL OBJ Voxelizer\n";
    out << "# One cube per occupied voxel; internal faces are omitted.\n";

    std::size_t vertex_base = 1;
    if (original_other_half && model_bounds != nullptr && selected_half != "none") {
        vertex_base = write_original_half_mesh_obj(
            out,
            *original_other_half,
            *model_bounds,
            selected_half,
            vertex_base,
            transition_width
        );
    }

    out << "\no voxelized_half_" << selected_half << '\n';
    for (const auto& voxel : voxels) {
        write_cube_vertices(out, cell_min_corner(bounds, voxel, voxel_size), voxel_size);

        const auto write_face = [&](int a, int b, int c, int d) {
            out << "f "
                << vertex_base + static_cast<std::size_t>(a - 1) << ' '
                << vertex_base + static_cast<std::size_t>(b - 1) << ' '
                << vertex_base + static_cast<std::size_t>(c - 1) << ' '
                << vertex_base + static_cast<std::size_t>(d - 1) << '\n';
        };

        if (!is_occupied(occupied, voxel.x, voxel.y, voxel.z - 1)) {
            write_face(1, 4, 3, 2);
        }
        if (!is_occupied(occupied, voxel.x, voxel.y, voxel.z + 1)) {
            write_face(5, 6, 7, 8);
        }
        if (!is_occupied(occupied, voxel.x, voxel.y - 1, voxel.z)) {
            write_face(1, 2, 6, 5);
        }
        if (!is_occupied(occupied, voxel.x, voxel.y + 1, voxel.z)) {
            write_face(4, 8, 7, 3);
        }
        if (!is_occupied(occupied, voxel.x - 1, voxel.y, voxel.z)) {
            write_face(1, 5, 8, 4);
        }
        if (!is_occupied(occupied, voxel.x + 1, voxel.y, voxel.z)) {
            write_face(2, 3, 7, 6);
        }

        vertex_base += 8;
    }
}

int main(int argc, char** argv) {
    try {
        const Options options = parse_args(argc, argv);

        Mesh mesh;
        if (!PMP::IO::read_polygon_mesh(options.input_obj.string(), mesh) || mesh.is_empty()) {
            throw std::runtime_error("Could not read a non-empty polygon mesh from: " + options.input_obj.string());
        }

        if (!CGAL::is_triangle_mesh(mesh)) {
            std::cout << "Triangulating polygon mesh faces...\n";
            PMP::triangulate_faces(mesh);
        }

        const Bounds model_bounds = mesh_bounds(mesh);
        const Bounds bounds = padded_bounds(model_bounds, options.voxel_size, options.padding_voxels);
        const GridShape shape = grid_shape(bounds, options.voxel_size);
        const std::size_t cell_count =
            static_cast<std::size_t>(shape.nx) *
            static_cast<std::size_t>(shape.ny) *
            static_cast<std::size_t>(shape.nz);

        if (cell_count > options.max_cells) {
            throw std::runtime_error(
                "Requested grid has " + std::to_string(cell_count) +
                " cells, which exceeds --max-cells. Increase --voxel-size or --max-cells."
            );
        }

        std::cout << "Mesh vertices: " << mesh.number_of_vertices() << '\n';
        std::cout << "Mesh faces: " << mesh.number_of_faces() << '\n';
        std::cout << "Grid: " << shape.nx << " x " << shape.ny << " x " << shape.nz
                  << " = " << cell_count << " cells\n";
        if (options.half != "none") {
            std::cout << "Half clipping: " << options.half << '\n';
        }
        if (options.include_other_half) {
            if (options.half == "none") {
                throw std::runtime_error("--include-other-half requires --half.");
            }
            std::cout << "Including original mesh on opposite half: " << opposite_half(options.half) << '\n';
        }
        if (options.write_split_objs && options.half == "none") {
            throw std::runtime_error("--write-split-objs requires --half.");
        }
        if (options.transition_width > 0.0) {
            if (options.half == "none") {
                throw std::runtime_error("--transition-width requires --half.");
            }
            std::cout << "Gradual transition width: " << options.transition_width << '\n';
        }

        std::vector<GridIndex> voxels;
        if (options.mode == "surface") {
            const auto face_range = faces(mesh);
            Tree tree(face_range.first, face_range.second, mesh);
            tree.accelerate_distance_queries();
            voxels = voxelize_surface(
                tree,
                bounds,
                model_bounds,
                shape,
                options.voxel_size,
                options.half,
                options.transition_width
            );
        } else {
            voxels = voxelize_solid(
                mesh,
                bounds,
                model_bounds,
                shape,
                options.voxel_size,
                options.half,
                options.transition_width
            );
        }

        std::cout << "Occupied voxels: " << voxels.size() << '\n';
        if (options.include_other_half) {
            write_voxel_obj(
                options.output_obj,
                voxels,
                bounds,
                options.voxel_size,
                &mesh,
                &model_bounds,
                options.half,
                options.transition_width
            );
        } else {
            write_voxel_obj(options.output_obj, voxels, bounds, options.voxel_size);
        }
        std::cout << "Wrote: " << options.output_obj << '\n';

        if (options.write_colored_ply) {
            const std::filesystem::path ply_output = options.ply_output.empty()
                ? path_with_suffix(options.output_obj, "_colored_voxels", ".ply")
                : options.ply_output;
            write_colored_voxel_ply(
                ply_output,
                voxels,
                bounds,
                model_bounds,
                options.voxel_size,
                options.palette
            );
            std::cout << "Wrote colored voxel PLY: " << ply_output << '\n';
        }

        if (options.write_split_objs) {
            const std::filesystem::path voxel_output = path_with_suffix(options.output_obj, "_voxel_layer", ".obj");
            const std::filesystem::path original_output = path_with_suffix(options.output_obj, "_original_layer", ".obj");

            write_voxel_obj(voxel_output, voxels, bounds, options.voxel_size);
            write_original_half_obj_file(original_output, mesh, model_bounds, options.half, options.transition_width);

            std::cout << "Wrote voxel OBJ layer: " << voxel_output << '\n';
            std::cout << "Wrote original OBJ layer: " << original_output << '\n';
        }
    } catch (const std::exception& ex) {
        std::cerr << "Error: " << ex.what() << '\n';
        return 1;
    }

    return 0;
}
