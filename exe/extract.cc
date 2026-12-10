#include <iostream>

#include "fmt/core.h"
#include "fmt/std.h"

#include "conf/options_parser.h"

#include "utl/progress_tracker.h"

#include "osr/extract/extract.h"

#include "osr/extract/visibility_hook.h"

using namespace osr;
using namespace boost::program_options;
namespace fs = std::filesystem;

struct config : public conf::configuration {
  config(std::filesystem::path in, std::filesystem::path out)
      : configuration{"Options"}, in_{std::move(in)}, out_{std::move(out)} {
    param(in_, "in,i", "OpenStreetMap .osm.pbf input path");
    param(out_, "out,o", "output directory");
    param(elevation_data_, "elevation_data,e", "directory with elevation data");
    param(with_platforms_, "with_platforms,p", "extract platform info");
    param(walking_algo_, "walking_algo,w", "algorithm for processing walking areas");
  }

  std::filesystem::path in_, out_, elevation_data_;
  bool with_platforms_{false};
  std::string walking_algo_{"NONE"}; // NONE or visibility-graph or "other" - RENAME LATER
};

int main(int ac, char const** av) {
  auto c = config{"./planet-latest.osm.pbf", "./osr"};

  conf::options_parser parser({&c});
  parser.read_command_line_args(ac, av);

  parser.read_configuration_file();

  parser.print_unrecognized(std::cout);
  parser.print_used(std::cout);

  if (!fs::is_regular_file(c.in_)) {
    fmt::println("input file {} not found", c.in_);
    return 1;
  }

  utl::activate_progress_tracker("osr");
  auto const silencer = utl::global_progress_bars{false};

  if (c.walking_algo_ == "NONE") {
    extract(c.with_platforms_, c.in_, c.out_, c.elevation_data_);
  }
  else if (c.walking_algo_ == "visibility-graph") {
    extract(c.with_platforms_, c.in_, c.out_, c.elevation_data_, visibility_graph_hook()); // should replace with real hook
  }
  else if (c.walking_algo_ == "other") {
    extract(c.with_platforms_, c.in_, c.out_, c.elevation_data_, walkable_areas_hook{}); // should replace with real hook
  }
  else {
    fmt::println("Invalid walking algorithm {}. Choose from NONE, visibility-graph, other",
      c.walking_algo_);
    return 1;
  }
}