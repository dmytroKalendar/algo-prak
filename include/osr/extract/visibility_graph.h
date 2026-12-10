#pragma once

#include <ranges>

#include "osr/point.h"
#include "walkable_areas.h"

// This file contains the functionality of visibility graph:
//    New datastructures
//    Calculation functions

namespace vis {

struct visibility_graph {
  std::vector<osr::area_connector> vertices_;
  std::vector<std::pair<std::uint32_t, std::uint32_t>> edges_; // holds indexes to the vertices elements
  // might replace pair<> with type geo::latlng
};

// For two points A and B need to check:
// A-B doesn't cross any barriers
// A-B doesn't cross any buildings
// A-B doesn't cross any inner rings (meaning any of the ring's ways). Buildings and inner rings can be combined as holes
// Only then can A-B be added as an edge

// A-B can be:
// Nodes of the outer ring
// Nodes of the inner rings
// Nodes of the barriers
// Nodes of the buildings

// Calculation source for intersection point: GeekForGeeks

inline bool same(osr::point const a, osr::point const b) {
  return a.lat_ == b.lat_ && a.lng_ == b.lng_;
}

/// converts raw (double) latlng to int32_t
inline osr::point to_point(geo::latlng const& p) {
  return osr::point::from_latlng(p);
}

/// @return > 0 : p is to the left of a->b
/// @return < 0 : p is to the right of a->b
/// @return   0 : p collinear to a->b (may lie on a->b, may also be outside a->b)
inline int64_t orient(osr::point const a, osr::point const b, osr::point const p) {
  return (int64_t{b.lng_} - a.lng_) * (int64_t{p.lat_} - a.lat_) - (int64_t{b.lat_} - a.lat_) * (int64_t{p.lng_} - a.lng_);
}

/// @return true if p lies on closed segment ab (assumes p is collinear with ab)
/// if not collinear: shows whether p is in the box
/// |a    |
/// |  \  |
/// |    b|
inline bool on_segment(osr::point const p, osr::point const a, osr::point const b) {
  return orient(a, b, p) == 0 && p.lng_ <= std::max(a.lng_, b.lng_) &&
         p.lng_ >= std::min(a.lng_, b.lng_) &&
         p.lat_ <= std::max(a.lat_, b.lat_) &&
         p.lat_ >= std::min(a.lat_, b.lat_);
}

///
/// @param a starting point
/// @param b end point
/// @param c start of a barrier/way
/// @param d end of a barrier/way
/// @return 0, if don't cross, 1 if touches, 2 if properly cross
inline int8_t segments_intersect(osr::point const a, osr::point const b, osr::point const c, osr::point const d) {
  // return early if no chances that they intersect
  if (std::max(a.lng_, b.lng_) < std::min(c.lng_, d.lng_) ||
      std::max(c.lng_, d.lng_) < std::min(a.lng_, b.lng_) ||
      std::max(a.lat_, b.lat_) < std::min(c.lat_, d.lat_) ||
      std::max(c.lat_, d.lat_) < std::min(a.lat_, b.lat_)) {
    return 0;
  }

  auto const o1 = orient(a, b, c);
  auto const o2 = orient(a, b, d);
  auto const o3 = orient(c, d, a);
  auto const o4 = orient(c, d, b);

  // proper crossing
  if (((o1 > 0 && o2 < 0) || (o1 < 0 && o2 > 0)) &&
      ((o3 > 0 && o4 < 0) || (o3 < 0 && o4 > 0))) {
    return 2;
  }

  if (on_segment(c, a, b) || on_segment(d, a, b) || on_segment(a, c, d) ||
      on_segment(b, c, d)) {
    return 1;
  }

  return 0;
}

/// Locate point relative to ring
/// 0 = outside, 1 = on the boundary, 2 = inside.
/// A = (x2, y2) - midpoint coordinates in doubled scale
/// Multiply coordinates by 2 to prevent rounding down. Use int64 to prevent overflow
inline int locate(std::vector<geo::latlng> const& ring, int64_t const x2, int64_t const y2) {

  bool inside = false;

  for (auto i = std::size_t{0U}; i != ring.size(); ++i) { // had to use raw indexes, can't avoid it

    auto const c = to_point(ring[i]);
    auto const d = to_point(ring[(i + 1U) % ring.size()]);
    auto const cx = 2 * int64_t{c.lat_}, cy = 2 * int64_t{c.lng_};
    auto const dx = 2 * int64_t{d.lat_}, dy = 2 * int64_t{d.lng_};

    auto const cross = (dx - cx) * (y2 - cy) - (dy - cy) * (x2 - cx);

    if (cross == 0 && std::min(cx, dx) <= x2 && x2 <= std::max(cx, dx) && std::min(cy, dy) <= y2 && y2 <= std::max(cy, dy)) {
      return 1;
    }

    if ((cy > y2) != (dy > y2) && (dy > cy ? cross > 0 : cross < 0)) {
      inside = !inside;
    }
  }

  return inside ? 2 : 0;
}

/// Inside the outline, not inside a hole
inline bool walkable(osr::walkable_area const& area,
                     std::vector<std::vector<geo::latlng> const*> const& holes,
                     int64_t const x2,
                     int64_t const y2) {
  if (locate(area.rings_[0].points_, x2, y2) == 0) {
    return false;
  }
  return std::ranges::none_of(holes, [&](std::vector<geo::latlng> const* hole) {return locate(*hole, x2, y2) == 2;});
}


///
/// @param area area to check
/// @param holes combination of inner rings and buildings
/// @param a point to start from
/// @param b end point
/// @return true if it's possible to walk from a to b without running into
/// anything
inline bool visible(osr::walkable_area const& area, std::vector<std::vector<geo::latlng> const*> const& holes, geo::latlng const& from, geo::latlng const& to) {
  auto const a = to_point(from);
  auto const b = to_point(to);
  if (same(a, b)) {
    return false;
  }


  // function which checks whether path a->b is accessible and doesn't cross the passed ring
  auto const check_access = [&](std::vector<geo::latlng> const& ring) {
    for (auto [i, c_coordinates] : std::views::enumerate(ring)) {
      auto const d_coordinates = ring[(i + 1U) % ring.size()];
      auto const c = to_point(c_coordinates);
      auto const d = to_point(d_coordinates);

      // c and d create a line
      // it is checked whether a->b doesn't cross c->d
      if (segments_intersect(a, b, c, d) == 2) {
        return false;
      }
      if (on_segment(c, a, b) && !same(c, a) && !same(c, b)) {
        return false;
      }
    }
    return true;
  };

  // check if crosses outer ring
  if (!check_access(area.rings_[0].points_)) {
    return false;
  }

  // check if crosses holes (inner rings + buildings)
  for (auto const* hole : holes) {
    if (!check_access(*hole)) {
      return false;
    }
  }

  // Barriers: a->b may only touch a barrier in its end points

  for (auto const& barrier : area.barriers_) {
    auto const c = to_point(barrier[0]);
    auto const d = to_point(barrier[1]);
    auto const relation = segments_intersect(a, b, c, d);
    if (relation == 0) {
      continue;
    }
    auto const collinear = orient(a, b, c) == 0 && orient(a, b, d) == 0;
    if (relation == 2 || collinear ||
        !(on_segment(a, c, d) || on_segment(b, c, d))) {
      return false;
    }
  }

  // Check whether both points are located inside the walkable area
  // Walkable ares isn't cleaned up, meaning that some buildings could have an edge which is fully outside.
  // Previous checks would mark this edge as valid -> need one more check
  // Pass the midpoint in doubled coordinates - (Ax + Bx) / 2, (Ay + By) / 2
  return walkable(area, holes, int64_t{a.lat_} + b.lat_, int64_t{a.lng_} + b.lng_);;
}

/// combines inner rings and buildings of an area into holes
inline std::vector<std::vector<geo::latlng> const*> holes_of_area(osr::walkable_area const& area) {
  auto holes = std::vector<std::vector<geo::latlng> const*>{};
  bool outer_ring_skipped = false;
  for (const auto& [osm_nodes_, points_] : area.rings_) {
    if (!outer_ring_skipped) {
      outer_ring_skipped = true;
      continue;
    }
    holes.push_back(&points_);
  }
  for (auto const& b : area.buildings_) {
    holes.push_back(&b);
  }
  return holes;
}

/// calculates visibility graph with vertices and edges
inline visibility_graph build_visibility_graph(osr::walkable_area const& area) {
  // define holes
  // define vertices (from area.rings[0] and holes)
  // define edges (check for visibility of vertices)
  // create graph

  auto graph = visibility_graph{};
  if (area.rings_.empty() || area.rings_[0].points_.size() < 4U) { // no rings or outer ring is very small (at most 3 edges)
    return graph;
  }

  auto const holes = holes_of_area(area);

  using key_t = std::pair<std::int32_t, std::int32_t>;
  // auto const key = [](geo::latlng const& p) { return key_t{p.lat_, p.lng_};}; // using double results in bugs
  auto const key = [](geo::latlng const& p) {
    auto const q = osr::point::from_latlng(p);
    return key_t{q.lat_, q.lng_};
  };

  auto vertices = std::map<key_t, osr::area_connector>{};

  // function for adding corners of a ring:
  auto const add_corners = [&](std::vector<geo::latlng> const& ring_points) {
    for (auto const& p : ring_points) {
      vertices.emplace(key(p), osr::area_connector{.pos_ = p});
      // duplicates are removed automatically
    }
  };
  add_corners(area.rings_[0].points_);  // adding point of the outer ring
  for (auto const* hole : holes) { // adding points of inner rings
    add_corners(*hole);
  }

  for (auto const& barrier : area.barriers_) { // adding points of a barrier
    for (auto const& p : barrier) {
      vertices.emplace(key(p), osr::area_connector{.pos_ = p});
    }
  }
  for (auto const& c : area.connectors_) { // replace artificial points with area connectors on the same location
    vertices.insert_or_assign(key(c.pos_), c);  // existing nodes win new ones
  }

  // keep only vertices in the free space of the outer ring (e.g. not a corner of a building that sticks out of the outline)
  for (auto const& [k, v] : vertices) {
    auto const p = v.pos_;
    if (walkable(area, holes, 2 * int64_t{to_point(p).lat_}, 2 * int64_t{to_point(p).lng_})) {
      graph.vertices_.push_back(v);
    }
  }

  for (auto i = std::uint32_t{0U}; i != graph.vertices_.size(); ++i) {
    for (auto j = i + 1U; j != graph.vertices_.size(); ++j) { // no need to check pairs (i, j) where j < i
      if (visible(area, holes, graph.vertices_[i].pos_, graph.vertices_[j].pos_)) {
        graph.edges_.emplace_back(i, j); // push indexes of the vertices instead of full points
      }
    }
  }
  
  return graph;
}

} // namespace vis