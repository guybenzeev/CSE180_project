#include "search/perception.hpp"

#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>

int main(int argc, char ** argv)
{
  using namespace warehouse_search;
  if (argc < 6) {
    std::cerr << "Usage: search_replay LOG baseline|frame|guarded|evidence|suppression|suppression_v2 "
      "CONFIRMATION_COUNT "
      "uniform|depth_quality|depth_confidence MINIMUM_VIEWS "
      "[--surface-to-center FRACTION] [--revisable-fragments COUNT] "
      "[--single-view-max-depth METERS] [--single-view-max-height METERS] "
      "[--map-bounds X Y YAW WIDTH_M HEIGHT_M] [--suppression-radius METERS] "
      "[--established-support COUNT] [--nearby-support COUNT] "
      "[--support-ratio RATIO] [--distinct-frames COUNT] "
      "[--independent-bearings COUNT] [--bearing-separation-deg DEGREES] "
      "[--lateral-pixels PIXELS] [--max-suppression-radius METERS] "
      "[--max-radial-offset METERS] "
      "[--viewpoints legacy|angular|angular_lateral|uncertainty_lateral|resolved_lateral|resolved] "
      "[--single-view optical_depth|range|uncertainty|range_uncertainty] "
      "[--angular-uncertainty none|pair|grouped] "
      "[--estimation average|kalman|viewpoint_kalman] [--legacy-image-size WIDTH HEIGHT] "
      "[--benchmark] [--explain] [--trace]\n";
    return 2;
  }
  try {
    const std::string mode = argv[2];
    if (mode != "baseline" && mode != "frame" && mode != "guarded" && mode != "evidence" &&
      mode != "suppression" && mode != "suppression_v2")
    {
      throw std::invalid_argument("invalid mode");
    }
    const auto positive = [](const std::string & value) {
        std::size_t end = 0;
        const auto count = std::stol(value, &end);
        if (count < 1 || end != value.size()) {throw std::invalid_argument("invalid count");}
        return static_cast<std::size_t>(count);
      };
    TrackingOptions options{positive(argv[3]), mode == "baseline",
      parse_weighting(argv[4]), positive(argv[5])};
    const bool suppression = mode == "suppression" || mode == "suppression_v2";
    if (mode == "suppression_v2") {
      options.suppression.neighborhood_m = .60;
      options.suppression.lateral_uncertainty_pixels = 5.;
      options.suppression.maximum_support_ratio = .18;
    }
    bool explain = false, trace = false, benchmark = false;
    std::size_t legacy_width = 0, legacy_height = 0;
    std::optional<MapBounds> map_bounds;
    for (int index = 6; index < argc; ++index) {
      const std::string argument = argv[index];
      if (argument == "--explain") {
        explain = true;
      } else if (argument == "--trace") {
        trace = true;
      } else if (argument == "--viewpoints" && index + 1 < argc) {
        options.viewpoint_assessment = parse_viewpoint_assessment(argv[++index]);
      } else if (argument == "--single-view" && index + 1 < argc) {
        options.confirmation.single_view_assessment = parse_single_view_assessment(argv[++index]);
      } else if (argument == "--angular-uncertainty" && index + 1 < argc) {
        options.confirmation.angular_uncertainty = parse_angular_uncertainty(argv[++index]);
      } else if (argument == "--estimation" && index + 1 < argc) {
        options.estimation = parse_estimation(argv[++index]);
      } else if (argument == "--legacy-image-size" && index + 2 < argc) {
        legacy_width = positive(argv[++index]);
        legacy_height = positive(argv[++index]);
      } else if (argument == "--benchmark") {
        benchmark = true;
      } else if (argument == "--surface-to-center" && index + 1 < argc) {
        std::size_t end = 0;
        const std::string value = argv[++index];
        options.surface_to_center_fraction = std::stod(value, &end);
        if (end != value.size()) {
          throw std::invalid_argument("invalid surface-to-center fraction");
        }
      } else if (argument == "--revisable-fragments" && index + 1 < argc) {
        options.revisable_fragment_evidence = positive(argv[++index]);
      } else if (argument == "--single-view-max-depth" && index + 1 < argc) {
        std::size_t end = 0;
        const std::string value = argv[++index];
        options.confirmation.single_view_strong_max_depth_m = std::stod(value, &end);
        if (end != value.size()) {throw std::invalid_argument("invalid single-view depth");}
      } else if (argument == "--single-view-max-height" && index + 1 < argc) {
        options.confirmation.single_view_max_projected_height_m = std::stod(argv[++index]);
      } else if (argument == "--map-bounds" && index + 5 < argc) {
        map_bounds = MapBounds{std::stod(argv[index + 1]), std::stod(argv[index + 2]),
          std::stod(argv[index + 3]), std::stod(argv[index + 4]), std::stod(argv[index + 5])};
        index += 5;
      } else if (argument == "--suppression-radius" && index + 1 < argc) {
        options.suppression.neighborhood_m = std::stod(argv[++index]);
      } else if (argument == "--established-support" && index + 1 < argc) {
        options.suppression.established_quality_support = positive(argv[++index]);
      } else if (argument == "--nearby-support" && index + 1 < argc) {
        options.suppression.nearby_quality_support = positive(argv[++index]);
      } else if (argument == "--support-ratio" && index + 1 < argc) {
        options.suppression.maximum_support_ratio = std::stod(argv[++index]);
      } else if (argument == "--distinct-frames" && index + 1 < argc) {
        options.suppression.distinct_simultaneous_frames = positive(argv[++index]);
      } else if (argument == "--independent-bearings" && index + 1 < argc) {
        options.suppression.independent_bearings = positive(argv[++index]);
      } else if (argument == "--bearing-separation-deg" && index + 1 < argc) {
        options.suppression.bearing_separation_rad =
          std::stod(argv[++index]) * std::acos(-1.) / 180.;
      } else if (argument == "--lateral-pixels" && index + 1 < argc) {
        options.suppression.lateral_uncertainty_pixels = std::stod(argv[++index]);
      } else if (argument == "--max-suppression-radius" && index + 1 < argc) {
        options.suppression.maximum_neighborhood_m = std::stod(argv[++index]);
      } else if (argument == "--max-radial-offset" && index + 1 < argc) {
        options.suppression.maximum_radial_offset_m = std::stod(argv[++index]);
      } else {
        throw std::invalid_argument("invalid replay option");
      }
    }
    if (mode == "guarded" || mode == "evidence" || suppression) {
      options.separation_frames = 2;
    }
    options.confirmation.enabled = mode == "evidence" || suppression;
    options.suppression.enabled = suppression;
    TrackStore tracks(.6, options);
    if (map_bounds) {tracks.set_map_bounds(*map_bounds);}
    std::ifstream log(argv[1]);
    if (!log) {throw std::runtime_error("could not open observation log");}
    std::cout << std::fixed << std::setprecision(6);
    std::vector<Observation> frame;
    std::size_t line_number = 0, frames = 0, observations = 0, headers = 0;
    std::size_t promoted = 0, demoted = 0;
    std::chrono::steady_clock::duration tracking_time{};
    std::map<std::size_t, TrackClassification> previous;
    const auto state_name = [](TrackClassification state) {
        return state == TrackClassification::confirmed ? "confirmed" :
               (state == TrackClassification::suppressed ? "suppressed" : "tentative");
      };
    const auto flush = [&]() {
        if (frame.empty()) {return;}
        const auto start = benchmark ? std::chrono::steady_clock::now() :
          std::chrono::steady_clock::time_point{};
        tracks.add_frame(frame.front().stamp, frame, trace ? &std::cout : nullptr);
        const auto states = tracks.classify_all();
        if (benchmark) {tracking_time += std::chrono::steady_clock::now() - start;}
        for (std::size_t index = 0; index < tracks.all().size(); ++index) {
          const auto id = tracks.all()[index].id;
          const auto found = previous.find(id);
          if (trace && states[index].classification == TrackClassification::confirmed &&
            (found == previous.end() || found->second != TrackClassification::confirmed))
          {
            std::cout << "confirmation " << frame.front().stamp << ' ' << id <<
              " quality_support=" << states[index].quality_support <<
              " independent_bearings=" << states[index].independent_bearings << '\n';
            tracks.write_confirmation_diagnostics(std::cout, tracks.all()[index], frame.front().stamp);
          }
          if (found != previous.end() && found->second == TrackClassification::suppressed &&
            states[index].classification == TrackClassification::confirmed) {++promoted;}
          if (found != previous.end() && found->second == TrackClassification::confirmed &&
            states[index].classification == TrackClassification::suppressed) {++demoted;}
          if ((explain || trace) && found != previous.end() &&
            found->second != states[index].classification &&
            (found->second == TrackClassification::suppressed ||
            states[index].classification == TrackClassification::suppressed))
          {
            std::cout << "classification_transition " << frame.front().stamp << ' ' << id <<
              " from=" << state_name(found->second) <<
              " to=" << state_name(states[index].classification) <<
              " reason=" << states[index].reason;
            if (states[index].influenced_by) {
              std::cout << " influenced_by=" << *states[index].influenced_by <<
                " distance_m=" << states[index].neighbor_distance <<
                " evaluation_radius_m=" << states[index].evaluation_radius <<
                " quality_support=" << states[index].quality_support <<
                " neighbor_quality_support=" << states[index].neighbor_quality_support <<
                " support_ratio=" << states[index].support_ratio <<
                " independent_bearings=" << states[index].independent_bearings <<
                " simultaneous_frames=" << states[index].simultaneous_frames;
            }
            std::cout << '\n';
          }
          previous[id] = states[index].classification;
        }
        ++frames;
        observations += frame.size();
        frame.clear();
      };
    for (std::string line; std::getline(log, line);) {
      ++line_number;
      if (line.rfind("# warehouse-observations-v1 ", 0) == 0) {
        if (++headers > 1) {throw std::runtime_error("use one capture per log");}
        continue;
      }
      std::istringstream input(line);
      std::string record;
      input >> record;
      if (record == "depth" || record.empty()) {continue;}
      Observation observation;
      if (record != "obs" || !read_observation(input, observation)) {
        throw std::runtime_error("invalid diagnostic record at line " + std::to_string(line_number));
      }
      if ((tracks.uses_measurement_uncertainty() || trace) && !observation.projection) {
        observation.projection = legacy_projection(observation, legacy_width, legacy_height);
      }
      if (!frame.empty() && observation.stamp != frame.front().stamp) {flush();}
      frame.push_back(observation);
    }
    flush();
    tracks.consolidate(trace ? &std::cout : nullptr);
    if (headers != 1) {throw std::runtime_error("expected a warehouse-observations-v1 capture");}
    if (explain) {tracks.write_merge_diagnostics(std::cout, 0);}
    if (trace) {
      for (const auto & track : tracks.all()) {
        for (const auto member : track.members) {
          std::cout << "track_member " << track.id << ' ' << member << '\n';
        }
        for (const auto & entry : track.evidence) {
          const auto & o = entry.second;
          std::cout << "track_obs " << track.id << ' ' << o.stamp << ' ' << o.position.x << ' ' <<
            o.position.y << ' ' << o.position.z << ' ' << o.confidence << ' ' <<
            o.camera_position.x << ' ' << o.camera_position.y << ' ' << o.camera_position.z << ' ' <<
            o.projected_width << ' ' << o.projected_height << ' ' << o.depth.valid << ' ' <<
            o.depth.total << ' ' << o.depth.median << ' ' << o.depth.mad << ' ' <<
            o.depth.selected_pixels << ' ' << o.depth.selected_mad << ' ' <<
            o.depth.depth.value_or(0.) << ' ' << o.box.center_x << ' ' << o.box.center_y << ' ' <<
            o.box.width << ' ' << o.box.height << ' ' << o.frame_ordinal << '\n';
        }
        for (const auto & pair : track.simultaneous) {
          for (const auto stamp : pair.second) {
            std::cout << "track_simultaneous " << track.id << ' ' << pair.first << ' ' << stamp << '\n';
          }
        }
      }
    }
    std::size_t confirmed = 0, suppressed = 0;
    const auto states = tracks.classify_all();
    for (std::size_t index = 0; index < tracks.all().size(); ++index) {
      const auto & track = tracks.all()[index];
      const auto state = states[index].classification;
      confirmed += state == TrackClassification::confirmed;
      suppressed += state == TrackClassification::suppressed;
      const char * label = state == TrackClassification::confirmed ? "Confirmed" :
        (state == TrackClassification::suppressed ? "Suppressed" : "Tentative");
      std::cout << label << " person " << track.id << ": (" <<
        track.mean.x << ", " << track.mean.y << ", " << track.mean.z << "), observations=" <<
        track.observations << '\n';
      if (track.covariance) {
        const auto & p = *track.covariance;
        std::cout << std::scientific << "track_covariance " << track.id << ' ' <<
          p.xx << ' ' << p.xy << ' ' << p.yy << ' ' << track.viewpoints.size() <<
          std::fixed << '\n';
      }
    }
    std::cout << "Replay: frames=" << frames << " localized=" << observations <<
      " confirmed=" << confirmed << " tentative=" << tracks.all().size() - confirmed - suppressed <<
      " suppressed=" << suppressed << " promoted=" << promoted << " demoted=" << demoted <<
      " retired=" << tracks.retired_ids().size() << '\n';
    if (benchmark) {
      std::cout << "Tracking milliseconds: " <<
        std::chrono::duration<double, std::milli>(tracking_time).count() << '\n';
    }
  } catch (const std::exception & error) {
    std::cerr << "Replay: " << error.what() << '\n';
    return 1;
  }
}
