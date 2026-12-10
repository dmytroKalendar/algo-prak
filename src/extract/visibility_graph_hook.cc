#include "osr/extract/visibility_hook.h"

#include <array>
#include <bit>
#include <optional>
#include <unordered_map>

#include "osr/extract/visibility_graph.h"
#include "osr/ways.h"

namespace osr {

level_t area_level(area_levels const& l) {
  return l.any_ || l.bits_ == 0U
             ? kNoLevel
             : level_t{static_cast<std::uint8_t>(std::countr_zero(l.bits_))};
}


walkable_areas_hook visibility_graph_hook() {
  return [=](std::filesystem::path const&,
             ways const& w,
             std::vector<walkable_area> const& areas,
             virtual_ways& vw) {

    // count existing ways at each connector
    // map from node index to count
    auto ways_at = std::unordered_map<std::uint64_t, int>{};
    for (auto const& area : areas) {
      for (auto const& c : area.connectors_) {
        ways_at.emplace(to_idx(c.node_), 0);
      }
    }
    for (auto i = way_idx_t::value_t{0U}; i != w.n_ways(); ++i) {
      for (auto const id : w.way_osm_nodes_[way_idx_t{i}]) {
        if (auto const it = ways_at.find(to_idx(id)); it != ways_at.end()) {
          ++it->second;
        }
      }
    }

    for (auto const& area : areas) {
      if (area.connectors_.size() < 2U) {
        // area is too small (just entry, no exit), no need to build the graph
        // might rethink this decision if routing in dead ends should work (use <1U, since having 0 connectors is stupid)
        continue;
      }

      auto graph = vis::build_visibility_graph(area);
      if (graph.edges_.empty()) {
        continue;  // no graph created, skip this area
      }

      auto const level = area_level(area.levels_);
      auto const props = virtual_ways::foot_way(level);
      auto const& vertices = graph.vertices_;

      // can sort edges by size: if a node is full, the longest edges are dropped
      /*
      std::ranges::sort(graph.edges_, {}, [&](auto const& e) {
        return geo::distance(vertices[e.first].pos_, vertices[e.second].pos_);
      });
      */

      // vertex without a node becomes a virtual node, when it is first used
      auto virtual_nodes = std::vector<std::optional<osm_node_idx_t>>(vertices.size());
      auto const node_of = [&](std::uint32_t const v) {
        if (to_idx(vertices[v].node_) != 0U) {
          return vertices[v].node_;  // connector: an existing node
        }
        if (!virtual_nodes[v].has_value()) {
          virtual_nodes[v] = vw.add_node(vertices[v].pos_, level);
        }
        return *virtual_nodes[v];
      };

      // separately keep track for existing connectors and virtual nodes
      auto virtual_count = std::vector<int>(vertices.size(), 0);
      auto const count = [&](std::uint32_t const v) -> int& {
        return to_idx(vertices[v].node_) != 0U ? ways_at[to_idx(vertices[v].node_)] : virtual_count[v];
      };

      for (auto const& [a, b] : graph.edges_) {
        if (count(a) >= kMaxWaysPerNode || count(b) >= kMaxWaysPerNode) {
          continue;  // drop edge, would exceed kMaxWaysPerNode for a or b
        }
        ++count(a);
        ++count(b);

        auto const nodes = std::array{node_of(a), node_of(b)};
        auto const polyline = std::array{vertices[a].pos_, vertices[b].pos_};
        vw.add_way(props, nodes, polyline);
      }
    }
  };
}

}  // namespace osr