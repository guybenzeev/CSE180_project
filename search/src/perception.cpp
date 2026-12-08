#include "search/perception.hpp"

#include <algorithm>
#include <cmath>
#include <istream>
#include <limits>
#include <ostream>
#include <stdexcept>
#include <utility>

namespace warehouse_search
{

bool CameraModel::valid() const
{
  return width > 0 && height > 0 && std::isfinite(fx) && std::isfinite(fy) &&
         std::isfinite(cx) && std::isfinite(cy) && fx > 0.0 && fy > 0.0;
}

std::optional<PixelRegion> central_region(
  const BoundingBox & box, std::size_t image_width, std::size_t image_height,
  double central_fraction)
{
  const auto max_index = static_cast<std::size_t>(std::numeric_limits<int>::max());
  if (image_width == 0 || image_height == 0 || image_width > max_index ||
    image_height > max_index || !std::isfinite(box.center_x) ||
    !std::isfinite(box.center_y) || !std::isfinite(box.width) ||
    !std::isfinite(box.height) || box.width <= 0.0 || box.height <= 0.0 ||
    !std::isfinite(central_fraction) || central_fraction <= 0.0 || central_fraction > 1.0)
  {
    return std::nullopt;
  }

  const auto clip = [](double value, std::size_t limit) {
      return std::clamp(value, 0.0, static_cast<double>(limit));
    };
  const double left = clip(box.center_x - box.width * 0.5, image_width);
  const double right = clip(box.center_x + box.width * 0.5, image_width);
  const double top = clip(box.center_y - box.height * 0.5, image_height);
  const double bottom = clip(box.center_y + box.height * 0.5, image_height);
  if (left >= right || top >= bottom) {
    return std::nullopt;
  }
  const double trim_x = 0.5 * (1.0 - central_fraction) * (right - left);
  const double trim_y = 0.5 * (1.0 - central_fraction) * (bottom - top);
  PixelRegion result{
    static_cast<int>(std::floor(left + trim_x)),
    static_cast<int>(std::floor(top + trim_y)),
    static_cast<int>(std::ceil(right - trim_x)),
    static_cast<int>(std::ceil(bottom - trim_y))};
  if (result.left >= result.right || result.top >= result.bottom) {
    return std::nullopt;
  }
  return result;
}

std::optional<double> median_depth(
  const std::vector<float> & image, std::size_t width, std::size_t height,
  const PixelRegion & region, double min_depth, double max_depth,
  std::size_t minimum_pixels, double minimum_valid_fraction)
{
  return measure_depth(image, width, height, region, min_depth, max_depth,
    minimum_pixels, minimum_valid_fraction, false).depth;
}

namespace
{
double median_of_sorted(const std::vector<float> & values)
{
  const auto middle = values.size() / 2;
  return (static_cast<double>(values[middle]) + values[(values.size() - 1) / 2]) * .5;
}

double median_deviation(const std::vector<float> & values, double median)
{
  std::vector<float> deviations;
  deviations.reserve(values.size());
  for (const auto value : values) {deviations.push_back(std::abs(value - median));}
  std::sort(deviations.begin(), deviations.end());
  return median_of_sorted(deviations);
}
}  // namespace

DepthQuality measure_depth(
  const std::vector<float> & image, std::size_t width, std::size_t height,
  const PixelRegion & region, double min_depth, double max_depth,
  std::size_t minimum_pixels, double minimum_valid_fraction, bool foreground)
{
  DepthQuality result;
  if (width == 0 || height == 0 || image.size() != width * height ||
    region.left < 0 || region.top < 0 || region.right > static_cast<int>(width) ||
    region.bottom > static_cast<int>(height) || region.left >= region.right ||
    region.top >= region.bottom || !std::isfinite(min_depth) ||
    !std::isfinite(max_depth) || min_depth <= 0.0 || max_depth <= min_depth ||
    !std::isfinite(minimum_valid_fraction) ||
    minimum_valid_fraction < 0.0 || minimum_valid_fraction > 1.0)
  {
    return result;
  }

  std::vector<float> values;
  std::vector<float> core;
  result.total = static_cast<std::size_t>(region.right - region.left) *
    static_cast<std::size_t>(region.bottom - region.top);
  const int inset_x = (region.right - region.left) / 4;
  const int inset_y = (region.bottom - region.top) / 4;
  values.reserve(result.total);
  for (int row = region.top; row < region.bottom; ++row) {
    for (int column = region.left; column < region.right; ++column) {
      const float value = image[static_cast<std::size_t>(row) * width + column];
      if (std::isfinite(value) && value >= min_depth && value <= max_depth) {
        values.push_back(value);
        if (foreground && row >= region.top + inset_y && row < region.bottom - inset_y &&
          column >= region.left + inset_x && column < region.right - inset_x)
        {
          core.push_back(value);
        }
      }
    }
  }
  result.valid = values.size();
  if (values.empty()) {return result;}
  std::sort(values.begin(), values.end());
  result.median = median_of_sorted(values);
  result.mad = median_deviation(values, result.median);
  const auto fraction_required = static_cast<std::size_t>(
    std::ceil(minimum_valid_fraction * static_cast<double>(result.total)));
  const auto required = std::max(minimum_pixels, fraction_required);
  if (result.valid < required) {return result;}
  result.depth = result.median;
  result.selected_pixels = result.valid;
  result.selected_mad = result.mad;
  if (!foreground) {return result;}

  // Ignore isolated near returns. A foreground band must occupy a useful
  // share of both the region and its center and stay narrow in depth.
  const auto support = std::max(required, static_cast<std::size_t>(std::ceil(.30 * result.valid)));
  for (std::size_t lo = 0; lo < values.size();) {
    auto hi = lo + 1;
    while (hi < values.size() && values[hi] - values[hi - 1] <= .25F &&
      values[hi] - values[lo] <= .65F)
    {
      ++hi;
    }
    const auto central = std::count_if(core.begin(), core.end(), [&](float depth) {
        return depth >= values[lo] && depth <= values[hi - 1];
      });
    if (hi - lo >= support && central > 0 && 4 * static_cast<std::size_t>(central) >= core.size()) {
      const std::vector<float> band(values.begin() + lo, values.begin() + hi);
      result.depth = median_of_sorted(band);
      result.selected_pixels = band.size();
      result.selected_mad = median_deviation(band, *result.depth);
      return result;
    }
    lo = hi;
  }
  return result;
}

std::optional<Point3> project_pixel(
  double u, double v, double depth, const CameraModel & camera)
{
  if (!camera.valid() || !std::isfinite(u) || !std::isfinite(v) ||
    !std::isfinite(depth) || depth <= 0.0)
  {
    return std::nullopt;
  }
  return Point3{
    (u - camera.cx) * depth / camera.fx,
    (v - camera.cy) * depth / camera.fy,
    depth};
}

std::optional<std::size_t> closest_timestamp(
  const std::vector<std::int64_t> & stamps_ns, std::int64_t target_ns,
  std::int64_t tolerance_ns)
{
  if (stamps_ns.empty() || tolerance_ns < 0) {
    return std::nullopt;
  }
  std::size_t best = 0;
  std::uint64_t best_delta = std::numeric_limits<std::uint64_t>::max();
  for (std::size_t index = 0; index < stamps_ns.size(); ++index) {
    const auto delta = stamps_ns[index] >= target_ns ?
      static_cast<std::uint64_t>(stamps_ns[index]) - static_cast<std::uint64_t>(target_ns) :
      static_cast<std::uint64_t>(target_ns) - static_cast<std::uint64_t>(stamps_ns[index]);
    if (delta < best_delta) {
      best = index;
      best_delta = delta;
    }
  }
  return best_delta <= static_cast<std::uint64_t>(tolerance_ns) ?
         std::optional<std::size_t>(best) : std::nullopt;
}

bool valid_person_point(const Point3 & point, double max_height)
{
  return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z) &&
         point.z >= 0.0 && point.z <= max_height;
}

namespace
{
double horizontal_distance(const Point3 & a, const Point3 & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

Observation surface_to_center(Observation observation, double fraction)
{
  if (fraction <= 0.0 || !std::isfinite(observation.projected_width) ||
    observation.projected_width <= 0.0)
  {
    return observation;
  }
  const double dx = observation.position.x - observation.camera_position.x;
  const double dy = observation.position.y - observation.camera_position.y;
  const double range = std::hypot(dx, dy);
  if (range > 0.0 && std::isfinite(range)) {
    const double offset = fraction * std::min(observation.projected_width, 1.0);
    observation.position.x += offset * dx / range;
    observation.position.y += offset * dy / range;
  }
  return observation;
}

// Rectangular Hungarian assignment. Dummy columns let a detection start a
// track. Their penalty makes cardinality take precedence over total distance.
std::vector<std::size_t> assign_frame(
  const std::vector<Observation> & observations, const std::vector<Track> & tracks, double gate)
{
  const auto rows = observations.size(), columns = tracks.size() + rows;
  const double unmatched = rows + 1.0;
  const auto cost = [&](std::size_t row, std::size_t column) {
      if (column > tracks.size()) {return unmatched;}
      const auto distance = horizontal_distance(
        observations[row - 1].position, tracks[column - 1].mean);
      return distance <= gate ? distance / gate : 2.0 * unmatched;
    };
  std::vector<double> u(rows + 1), v(columns + 1);
  std::vector<std::size_t> owner(columns + 1), predecessor(columns + 1);
  for (std::size_t row = 1; row <= rows; ++row) {
    owner[0] = row;
    std::size_t column = 0;
    std::vector<double> best(columns + 1, std::numeric_limits<double>::infinity());
    std::vector<bool> used(columns + 1);
    do {
      used[column] = true;
      double step = std::numeric_limits<double>::infinity();
      std::size_t next = 0;
      for (std::size_t candidate = 1; candidate <= columns; ++candidate) {
        if (used[candidate]) {continue;}
        const auto reduced = cost(owner[column], candidate) - u[owner[column]] - v[candidate];
        if (reduced < best[candidate]) {
          best[candidate] = reduced;
          predecessor[candidate] = column;
        }
        if (best[candidate] < step) {
          step = best[candidate];
          next = candidate;
        }
      }
      for (std::size_t candidate = 0; candidate <= columns; ++candidate) {
        if (used[candidate]) {
          u[owner[candidate]] += step;
          v[candidate] -= step;
        } else {
          best[candidate] -= step;
        }
      }
      column = next;
    } while (owner[column] != 0);
    do {
      const auto previous = predecessor[column];
      owner[column] = owner[previous];
      column = previous;
    } while (column != 0);
  }
  std::vector<std::size_t> result(rows, tracks.size());
  for (std::size_t column = 1; column <= tracks.size(); ++column) {
    if (owner[column] != 0) {result[owner[column] - 1] = column - 1;}
  }
  return result;
}

bool distinct_boxes(const Observation & a, const Observation & b)
{
  const auto & x = a.box;
  const auto & y = b.box;
  if (a.confidence < .50 || b.confidence < .50 ||
    std::min({x.width, x.height, y.width, y.height}) <= 0)
  {
    return false;
  }
  const auto overlap = [](double c1, double d1, double c2, double d2) {
      return std::max(0.0, std::min(c1 + d1 / 2, c2 + d2 / 2) -
        std::max(c1 - d1 / 2, c2 - d2 / 2));
    };
  const auto intersection =
    overlap(x.center_x, x.width, y.center_x, y.width) *
    overlap(x.center_y, x.height, y.center_y, y.height);
  return intersection <= .25 * (x.width * x.height + y.width * y.height - intersection);
}
}  // namespace

bool MapBounds::valid() const
{
  return std::isfinite(x) && std::isfinite(y) && std::isfinite(yaw) &&
         std::isfinite(width_m) && width_m > 0. && std::isfinite(height_m) && height_m > 0.;
}

bool MapBounds::contains(const Point3 & point) const
{
  const double dx = point.x - x;
  const double dy = point.y - y;
  const double local_x = std::cos(yaw) * dx + std::sin(yaw) * dy;
  const double local_y = -std::sin(yaw) * dx + std::cos(yaw) * dy;
  return local_x >= 0. && local_y >= 0. && local_x < width_m && local_y < height_m;
}

TrackStore::TrackStore(double merge_distance, std::size_t confirmation_count)
: TrackStore(merge_distance, TrackingOptions{confirmation_count}) {}

TrackStore::TrackStore(double merge_distance, TrackingOptions options)
: merge_distance_(merge_distance), options_(options)
{
  if (!std::isfinite(merge_distance) || merge_distance <= 0.0 ||
    options.confirmation_count < 2 || options.minimum_views < 1 || options.separation_frames < 1 ||
    options.confirmation.strong_count < 2 || !std::isfinite(options.surface_to_center_fraction) ||
    options.surface_to_center_fraction < 0.0 || options.surface_to_center_fraction > 1.0 ||
    !std::isfinite(options.confirmation.single_view_strong_max_depth_m) ||
    options.confirmation.single_view_strong_max_depth_m <= 0.0 ||
    !std::isfinite(options.confirmation.single_view_max_projected_height_m) ||
    options.confirmation.single_view_max_projected_height_m <= 0.0 ||
    !std::isfinite(options.suppression.neighborhood_m) ||
    options.suppression.neighborhood_m < merge_distance ||
    options.suppression.established_quality_support < 2 ||
    options.suppression.nearby_quality_support < 2 ||
    !std::isfinite(options.suppression.maximum_support_ratio) ||
    options.suppression.maximum_support_ratio <= 0.0 ||
    options.suppression.maximum_support_ratio >= 1.0 ||
    options.suppression.distinct_simultaneous_frames < 1 ||
    options.suppression.independent_bearings < 2 ||
    !std::isfinite(options.suppression.bearing_separation_rad) ||
    options.suppression.bearing_separation_rad <= 0.0 ||
    options.suppression.bearing_separation_rad > std::acos(-1.0) ||
    !std::isfinite(options.suppression.lateral_uncertainty_pixels) ||
    options.suppression.lateral_uncertainty_pixels < 0.0 ||
    !std::isfinite(options.suppression.maximum_neighborhood_m) ||
    !std::isfinite(options.suppression.maximum_radial_offset_m) ||
    options.suppression.maximum_radial_offset_m <= 0.0 ||
    (options.suppression.lateral_uncertainty_pixels > 0.0 &&
    options.suppression.maximum_neighborhood_m < options.suppression.neighborhood_m))
  {
    throw std::invalid_argument("invalid tracking parameters");
  }
}

void TrackStore::set_map_bounds(const MapBounds & bounds)
{
  if (!bounds.valid()) {throw std::invalid_argument("invalid map bounds");}
  map_bounds_ = bounds;
}

double TrackStore::weight(const Observation & observation) const
{
  if (options_.weighting == Weighting::uniform || !observation.depth.depth) {return 1.0;}
  const auto range = *observation.depth.depth;
  const auto dispersion = observation.depth.selected_mad;
  const double quality = 1.0 /
    (1.0 + std::pow(range / 6.0, 2) + std::pow(dispersion / .15, 2));
  return std::max(.1, options_.weighting == Weighting::depth_confidence ?
    quality * std::clamp(observation.confidence, .5, 1.0) : quality);
}

void TrackStore::update(Track & track, const Observation & observation)
{
  if (!track.evidence.emplace(observation.stamp, observation).second) {return;}
  const double importance = weight(observation);
  track.weight += importance;
  const auto ratio = importance / track.weight;
  if (options_.estimation != Estimation::average) {
    update_position(track, observation, options_.estimation);
  } else {
    track.mean.x += ratio * (observation.position.x - track.mean.x);
    track.mean.y += ratio * (observation.position.y - track.mean.y);
  }
  track.mean.z += ratio * (observation.position.z - track.mean.z);
  track.observations = track.evidence.size();
}

std::size_t TrackStore::start(const Observation & observation)
{
  Track track;
  track.id = next_id_++;
  track.members.push_back(track.id);
  update(track, observation);
  tracks_.push_back(std::move(track));
  return tracks_.size() - 1;
}

void TrackStore::add_frame(
  std::int64_t timestamp, const std::vector<Observation> & observations, std::ostream * trace)
{
  std::vector<Observation> centered;
  if (options_.surface_to_center_fraction > 0.) {
    centered.reserve(observations.size());
    for (const auto & observation : observations) {
      centered.push_back(surface_to_center(observation, options_.surface_to_center_fraction));
    }
  }
  const auto & inputs = options_.surface_to_center_fraction > 0. ? centered : observations;
  const auto trace_assignment = [&](std::size_t ordinal, std::size_t index, bool created, double distance) {
      if (trace) {
        *trace << "association " << timestamp << ' ' << ordinal << ' ' << tracks_[index].id <<
          ' ' << (created ? "create" : "match") << ' ' << distance << '\n';
      }
    };
  const auto trace_means = [&]() {
      if (!trace) {return;}
      for (const auto & track : tracks_) {
        *trace << "track_mean " << timestamp << ' ' << track.id << ' ' << track.mean.x << ' ' <<
          track.mean.y << ' ' << track.mean.z << ' ' << track.observations << '\n';
      }
    };
  if (options_.baseline) {
    for (std::size_t index = 0; index < inputs.size(); ++index) {
      auto observation = inputs[index];
      observation.stamp = timestamp;
      observation.frame_ordinal = index;
      auto nearest = tracks_.size();
      double best = merge_distance_;
      for (std::size_t index = 0; index < tracks_.size(); ++index) {
        const auto distance = horizontal_distance(tracks_[index].mean, observation.position);
        if (distance <= best) {
          nearest = index;
          best = distance;
        }
      }
      const bool created = nearest == tracks_.size();
      if (created) {nearest = start(observation);}
      else {update(tracks_[nearest], observation);}
      trace_assignment(index, nearest, created, created ? -1. : best);
    }
    trace_means();
    return;
  }
  if (inputs.empty() || !processed_.insert(timestamp).second) {return;}

  auto matched = assign_frame(inputs, tracks_, merge_distance_);
  const auto previous_count = tracks_.size();
  for (std::size_t index = 0; index < inputs.size(); ++index) {
    auto observation = inputs[index];
    observation.stamp = timestamp;
    observation.frame_ordinal = index;
    const bool created = matched[index] == previous_count;
    double distance = -1.;
    if (created) {matched[index] = start(observation);}
    else {
      if (trace) {distance = horizontal_distance(tracks_[matched[index]].mean, observation.position);}
      update(tracks_[matched[index]], observation);
    }
    trace_assignment(index, matched[index], created, distance);
  }
  for (std::size_t a = 0; a < observations.size(); ++a) {
    for (std::size_t b = a + 1; b < observations.size(); ++b) {
      if (distinct_boxes(observations[a], observations[b])) {
        auto & first = tracks_[matched[a]];
        auto & second = tracks_[matched[b]];
        first.simultaneous[second.id].insert(timestamp);
        second.simultaneous[first.id].insert(timestamp);
        if (trace) {*trace << "separation " << timestamp << ' ' << first.id << ' ' << second.id << '\n';}
      }
    }
  }
  consolidate(trace, timestamp);
  trace_means();
}

MergeAssessment TrackStore::assess_merge(const Track & first, const Track & second) const
{
  MergeAssessment report;
  report.distance = horizontal_distance(first.mean, second.mean);
  report.greatest_fragment_distance = report.distance;
  const auto reject = [&](const char * reason) {
      report.verdict = reason;
      report.eligible = false;
      return report;
    };
  if (report.distance > merge_distance_) {return reject("distance_gate");}

  std::set<std::int64_t> simultaneous;
  const auto collect = [&](const Track & track, const Track & other) {
      for (const auto id : other.members) {
        const auto match = track.simultaneous.find(id);
        if (match != track.simultaneous.end()) {
          simultaneous.insert(match->second.begin(), match->second.end());
        }
      }
    };
  collect(first, second);
  collect(second, first);
  report.simultaneous_frames = simultaneous.size();
  if (report.simultaneous_frames >= options_.separation_frames) {
    return reject("simultaneous_supported");
  }
  if (!simultaneous.empty()) {
    // Delay a merge after a single reliable co-detection. A second one
    // protects the pair permanently in the two-frame profile. Otherwise,
    // wait for more observations of either track before reconsidering it.
    const auto last = *simultaneous.rbegin();
    auto a = first.evidence.upper_bound(last);
    auto b = second.evidence.upper_bound(last);
    while (report.later_frames < options_.separation_hold_frames &&
      (a != first.evidence.end() || b != second.evidence.end()))
    {
      ++report.later_frames;
      if (b == second.evidence.end() ||
        (a != first.evidence.end() && a->first < b->first)) {++a;}
      else if (a == first.evidence.end() || b->first < a->first) {++b;}
      else {++a; ++b;}
    }
    if (report.later_frames < options_.separation_hold_frames) {
      return reject("simultaneous_provisional");
    }
  }
  // Keep the means that justified earlier joins. Future joins must agree
  // with every fragment, even after an aggregate mean shifts.
  const auto measure = [&](const auto & a, const auto & b) {
      report.greatest_fragment_distance =
        std::max(report.greatest_fragment_distance, horizontal_distance(a, b));
    };
  for (const auto & a : first.merge_anchors) {
    measure(a, second.mean);
    for (const auto & b : second.merge_anchors) {
      measure(a, b);
    }
  }
  for (const auto & b : second.merge_anchors) {measure(first.mean, b);}
  if (report.greatest_fragment_distance > merge_distance_) {
    const auto coherent = [&](const Track & track) {
        const auto supported = static_cast<std::size_t>(std::count_if(
          track.evidence.begin(), track.evidence.end(), [&](const auto & entry) {
            return horizontal_distance(entry.second.position, track.mean) <=
                   options_.confirmation.consistency_m;
          }));
        return supported >= options_.revisable_fragment_evidence &&
               supported >= track.observations - supported;
      };
    // Current, coherent measurements can supersede historical centers.
    // Any retained co-detection vote still protects an anchor-blocked pair.
    if (options_.revisable_fragment_evidence == 0 || !simultaneous.empty() ||
      !coherent(first) || !coherent(second))
    {
      return reject("fragment_anchor");
    }
    report.verdict = "anchor_revised";
  }
  return report;
}

void TrackStore::write_merge_diagnostics(std::ostream & out, std::int64_t stamp) const
{
  for (std::size_t i = 0; i < tracks_.size(); ++i) {
    for (std::size_t j = i + 1; j < tracks_.size(); ++j) {
      const auto & first = tracks_[i];
      const auto & second = tracks_[j];
      if (horizontal_distance(first.mean, second.mean) > 1.2) {continue;}
      const auto report = assess_merge(first, second);
      const auto shared = std::count_if(first.evidence.begin(), first.evidence.end(),
        [&](const auto & entry) {return second.evidence.count(entry.first) != 0;});
      out << "merge_pair " << stamp << ' ' << first.id << ' ' << second.id <<
        " distance_m=" << report.distance << " verdict=" <<
        (options_.baseline ? "baseline_disabled" : report.verdict) <<
        " simultaneous_frames=" << report.simultaneous_frames <<
        " later_frames=" << report.later_frames << " shared_timestamps=" << shared <<
        " max_checked_fragment_m=" << report.greatest_fragment_distance << '\n';
    }
  }
  const auto classifications = classify_all();
  for (std::size_t index = 0; index < tracks_.size(); ++index) {
    const auto & assessment = classifications[index];
    const char * state = assessment.classification == TrackClassification::confirmed ?
      "confirmed" : (assessment.classification == TrackClassification::suppressed ?
      "suppressed" : "tentative");
    out << "classification " << stamp << ' ' << tracks_[index].id << " state=" <<
      state << " reason=" << assessment.reason <<
      " quality_support=" << assessment.quality_support <<
      " independent_bearings=" << assessment.independent_bearings;
    if (assessment.influenced_by) {
      out << " influenced_by=" << *assessment.influenced_by <<
        " distance_m=" << assessment.neighbor_distance <<
        " evaluation_radius_m=" << assessment.evaluation_radius <<
        " neighbor_quality_support=" << assessment.neighbor_quality_support <<
        " support_ratio=" << assessment.support_ratio <<
        " simultaneous_frames=" << assessment.simultaneous_frames;
    }
    out << '\n';
  }
}

void TrackStore::consolidate(std::ostream * trace, std::int64_t stamp)
{
  if (options_.baseline) {return;}
  while (true) {
    std::size_t a = 0, b = 0;
    double best = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < tracks_.size(); ++i) {
      for (std::size_t j = i + 1; j < tracks_.size(); ++j) {
        const auto distance = horizontal_distance(tracks_[i].mean, tracks_[j].mean);
        if (distance < best && assess_merge(tracks_[i], tracks_[j]).eligible) {
          a = i;
          b = j;
          best = distance;
        }
      }
    }
    if (a == b) {return;}
    // Tracks stay in ascending ID order. Retain the older ID and its record
    // for any shared timestamp, and add exactly one vote per other image.
    auto & keep = tracks_[a];
    const auto & retire = tracks_[b];
    if (trace) {
      const auto assessment = assess_merge(keep, retire);
      *trace << "merge " << stamp << ' ' << keep.id << ' ' << retire.id << ' ' <<
        assessment.verdict << ' ' << assessment.distance << ' ' <<
        assessment.greatest_fragment_distance << ' ' << keep.mean.x << ' ' << keep.mean.y << ' ' <<
        retire.mean.x << ' ' << retire.mean.y << '\n';
    }
    if (keep.merge_anchors.empty()) {keep.merge_anchors.push_back(keep.mean);}
    if (retire.merge_anchors.empty()) {keep.merge_anchors.push_back(retire.mean);}
    else {
      keep.merge_anchors.insert(keep.merge_anchors.end(),
        retire.merge_anchors.begin(), retire.merge_anchors.end());
    }
    keep.members.insert(keep.members.end(), retire.members.begin(), retire.members.end());
    for (const auto & entry : retire.simultaneous) {
      auto & stamps = keep.simultaneous[entry.first];
      stamps.insert(entry.second.begin(), entry.second.end());
    }
    for (const auto & entry : retire.evidence) {update(keep, entry.second);}
    if (options_.estimation == Estimation::viewpoint_kalman) {
      // Rebuild from the unique retained stamps in acquisition order.
      keep.viewpoints.clear();
      for (const auto & entry : keep.evidence) {
        update_position(keep, entry.second, options_.estimation);
      }
    }
    retired_ids_.push_back(retire.id);
    tracks_.erase(tracks_.begin() + b);
  }
}

namespace
{
bool enough_geometric_views(
  const Point3 & mean, const std::vector<const Observation *> & observations, std::size_t minimum,
  ViewpointAssessment assessment, const EvidenceConfirmation & criteria,
  ConfirmationEvidence * details)
{
  struct Ray
  {
    double x, y, range, transverse;
    CovarianceXY covariance;
    const Observation * observation;
  };
  std::vector<Ray> views;
  const double angular_cosine = std::cos(25. * std::acos(-1.) / 180.);
  constexpr double lateral_baseline = .75;
  constexpr double normal_95_percent = 1.96;
  const bool assess_uncertainty = assessment == ViewpointAssessment::uncertainty_lateral;
  const bool require_resolved_vote = assessment == ViewpointAssessment::resolved ||
    assessment == ViewpointAssessment::resolved_lateral;
  const auto angular_policy = criteria.angular_uncertainty;
  const double limit = criteria.strong_consistency_m;
  std::optional<bool> grouped_precise;
  // A lateral baseline of 0.75 m at the existing 8 m reference range.
  const double lateral_cosine = 8. / std::hypot(8., lateral_baseline);
  const auto angular_precise = [&](const Ray & ray, const Ray & previous) {
      if (angular_policy == AngularUncertainty::pair) {
        return independent_pair_uncertainty(ray.covariance, previous.covariance) <= limit;
      }
      if (angular_policy == AngularUncertainty::grouped) {
        if (!grouped_precise) {
          const auto estimate = grouped_uncertainty(observations, mean);
          grouped_precise = estimate && estimate->groups >= minimum &&
            major_axis_uncertainty(estimate->covariance) <= limit;
        }
        return *grouped_precise;
      }
      return true;
    };
  const auto independent = [&](const Ray & ray, const Ray & previous) -> const char * {
      const bool resolved_vote = std::min(ray.transverse, previous.transverse) <= limit;
      if (assessment == ViewpointAssessment::resolved && !resolved_vote) {
        return nullptr;
      }
      const double dot = ray.x * previous.x + ray.y * previous.y;
      if (dot <= angular_cosine) {return angular_precise(ray, previous) ? "angular" : nullptr;}
      if (assessment == ViewpointAssessment::angular || dot > lateral_cosine) {return nullptr;}
      if (require_resolved_vote && !resolved_vote) {return nullptr;}
      const double sine = std::abs(ray.x * previous.y - ray.y * previous.x);
      const double separation = std::min(ray.range, previous.range) * sine;
      const double required = assess_uncertainty ?
        std::max(lateral_baseline, normal_95_percent * std::hypot(ray.transverse, previous.transverse)) :
        lateral_baseline;
      return separation >= required ? "lateral" : nullptr;
    };
  for (const auto * observation : observations) {
    const auto & camera = observation->camera_position;
    const double x = camera.x - mean.x;
    const double y = camera.y - mean.y;
    const double range = std::hypot(x, y);
    if (!(range > 0.) || !std::isfinite(range)) {continue;}
    const double transverse = (assess_uncertainty || require_resolved_vote) ?
      transverse_uncertainty(*observation) : 0.;
    const auto covariance = angular_policy == AngularUncertainty::pair ?
      measurement_covariance(*observation) : CovarianceXY{};
    const Ray ray{x / range, y / range, range, transverse, covariance, observation};
    const auto differs = [&](const Ray & previous) {return independent(ray, previous);};
    if (minimum == 2) {
      for (const auto & previous : views) {
        if (const auto geometry = independent(ray, previous)) {
          if (details) {
            details->viewpoints = {previous.observation, observation};
            details->geometry = geometry;
          }
          return true;
        }
      }
      views.push_back(ray);
    } else if (std::all_of(views.begin(), views.end(), differs)) {
      views.push_back(ray);
      if (views.size() >= minimum) {
        if (details) {
          for (const auto & view : views) {details->viewpoints.push_back(view.observation);}
          details->geometry = "pairwise";
        }
        return true;
      }
    }
  }
  return false;
}

bool enough_views(
  const Point3 & mean, const std::vector<const Observation *> & observations, std::size_t minimum,
  ViewpointAssessment assessment, const EvidenceConfirmation & criteria,
  ConfirmationEvidence * details)
{
  if (minimum == 1) {return !observations.empty();}
  if (assessment != ViewpointAssessment::legacy) {
    return enough_geometric_views(
      mean, observations, minimum, assessment, criteria, details);
  }
  std::vector<const Observation *> views;
  const auto bearing = [&](const Point3 & camera) {
      return std::atan2(camera.y - mean.y, camera.x - mean.x);
    };
  for (const auto * observation : observations) {
    const auto & camera = observation->camera_position;
    if (std::all_of(views.begin(), views.end(), [&](const auto * previous) {
        return horizontal_distance(camera, previous->camera_position) >= .75 ||
               std::abs(std::remainder(bearing(camera) - bearing(previous->camera_position),
                 2 * std::acos(-1))) >=
               25 * std::acos(-1) / 180;
      }))
    {
      views.push_back(observation);
      if (views.size() >= minimum) {
        if (details) {
          details->viewpoints = std::move(views);
          details->geometry = "legacy";
        }
        return true;
      }
    }
  }
  return false;
}

bool quality_observation(
  const Track & track, const Observation & observation, const EvidenceConfirmation & criteria)
{
  const auto & depth = observation.depth;
  const auto spread = horizontal_distance(observation.position, track.mean);
  const bool low_short = observation.position.z < criteria.low_body_point_m &&
    observation.projected_height < criteria.short_box_m;
  return !low_short && depth.depth && depth.total != 0 &&
         depth.selected_pixels >= .25 * depth.total && depth.selected_mad <= .18 &&
         observation.confidence >= criteria.minimum_confidence && spread <= criteria.consistency_m;
}

double viewing_range(const Observation & observation)
{
  return std::hypot(horizontal_distance(observation.position, observation.camera_position),
    observation.position.z - observation.camera_position.z);
}

bool single_view_quality(const Observation & observation, const EvidenceConfirmation & criteria)
{
  const auto assessment = criteria.single_view_assessment;
  const bool use_range = assessment == SingleViewAssessment::range ||
    assessment == SingleViewAssessment::range_uncertainty;
  const bool use_uncertainty = assessment == SingleViewAssessment::uncertainty ||
    assessment == SingleViewAssessment::range_uncertainty;
  const double distance = use_range ? viewing_range(observation) : *observation.depth.depth;
  return distance <= criteria.single_view_strong_max_depth_m &&
         observation.projected_height <= criteria.single_view_max_projected_height_m &&
         (!use_uncertainty || transverse_uncertainty(observation) <= criteria.strong_consistency_m);
}

std::vector<const Observation *> quality_observations(
  const Track & track, const EvidenceConfirmation & criteria)
{
  std::vector<const Observation *> result;
  for (const auto & entry : track.evidence) {
    if (quality_observation(track, entry.second, criteria)) {result.push_back(&entry.second);}
  }
  return result;
}

std::size_t independent_bearings(
  const Track & track, const std::vector<const Observation *> & observations, double separation)
{
  std::vector<double> bearings;
  for (const auto * observation : observations) {
    const auto bearing = std::atan2(
      observation->camera_position.y - track.mean.y,
      observation->camera_position.x - track.mean.x);
    if (std::all_of(bearings.begin(), bearings.end(), [&](double previous) {
        return std::abs(std::remainder(bearing - previous, 2 * std::acos(-1.0))) >= separation;
      }))
    {
      bearings.push_back(bearing);
    }
  }
  return bearings.size();
}

std::size_t simultaneous_frames(const Track & first, const Track & second)
{
  std::set<std::int64_t> stamps;
  const auto collect = [&](const Track & track, const Track & other) {
      for (const auto id : other.members) {
        const auto found = track.simultaneous.find(id);
        if (found != track.simultaneous.end()) {
          stamps.insert(found->second.begin(), found->second.end());
        }
      }
    };
  collect(first, second);
  collect(second, first);
  return stamps.size();
}

double lateral_neighborhood(
  const std::vector<const Observation *> & votes, const SecondarySuppression & policy)
{
  std::vector<double> pixel_scales;
  for (const auto * vote : votes) {
    if (vote->box.width > 0. && vote->projected_width > 0.) {
      const double scale = vote->projected_width / vote->box.width;
      if (std::isfinite(scale)) {pixel_scales.push_back(scale);}
    }
  }
  if (pixel_scales.size() <= votes.size() / 2) {return policy.neighborhood_m;}
  auto median = pixel_scales.begin() + (pixel_scales.size() - 1) / 2;
  std::nth_element(pixel_scales.begin(), median, pixel_scales.end());
  return std::min(policy.maximum_neighborhood_m,
    policy.neighborhood_m + policy.lateral_uncertainty_pixels * *median);
}

bool predominantly_lateral(
  const Track & candidate, const Track & neighbor,
  const std::vector<const Observation *> & votes, double max_radial)
{
  const auto corroborating = std::count_if(votes.begin(), votes.end(), [&](const auto * vote) {
      const auto & camera = vote->camera_position;
      return std::abs(horizontal_distance(camera, candidate.mean) -
             horizontal_distance(camera, neighbor.mean)) <= max_radial;
    });
  return static_cast<std::size_t>(corroborating) > votes.size() / 2;
}

}  // namespace

const char * TrackStore::confirmation_reason(const Track & track, ConfirmationEvidence * details) const
{
  const auto & criteria = options_.confirmation;
  const auto accept = [&](const char * reason, const std::vector<const Observation *> & votes) {
      if (details) {details->qualifying = votes;}
      return reason;
    };
  const auto views = [&](const auto & votes) {
      return enough_views(track.mean, votes, options_.minimum_views,
        options_.viewpoint_assessment, criteria, details);
    };
  if (!criteria.enabled) {
    if (track.observations < options_.confirmation_count) {return nullptr;}
    if (options_.minimum_views == 1 && !details) {return "count";}
    std::vector<const Observation *> votes;
    for (const auto & entry : track.evidence) {votes.push_back(&entry.second);}
    return views(votes) ? accept("count", votes) : nullptr;
  }

  if (track.observations < std::min(options_.confirmation_count, criteria.strong_count)) {
    return nullptr;
  }
  std::vector<const Observation *> votes;
  std::vector<const Observation *> strong_votes, persistent_votes;
  std::vector<const Observation *> single_strong, single_persistent;
  std::size_t near_strong = 0, near_persistent = 0;
  for (const auto & entry : track.evidence) {
    const auto & observation = entry.second;
    const auto & depth = observation.depth;
    const auto spread = horizontal_distance(observation.position, track.mean);
    const bool low_short = observation.position.z < criteria.low_body_point_m &&
      observation.projected_height < criteria.short_box_m;
    if (low_short || !depth.depth || depth.total == 0 ||
      depth.selected_pixels < .25 * depth.total || depth.selected_mad > .18 ||
      observation.confidence < criteria.minimum_confidence || spread > criteria.consistency_m)
    {
      continue;
    }
    votes.push_back(&observation);
    if (depth.selected_pixels >= .5 * depth.total && depth.selected_mad <= .08 &&
      spread <= criteria.strong_consistency_m)
    {
      const bool single = single_view_quality(observation, criteria);
      if (observation.confidence >= criteria.strong_confidence) {
        near_strong += single;
        if (single && details) {single_strong.push_back(&observation);}
        if (near_strong >= criteria.strong_count) {return accept("single_strong", single_strong);}
        strong_votes.push_back(&observation);
      }
      if (observation.confidence >= criteria.persistent_confidence) {
        near_persistent += single;
        if (single && details) {single_persistent.push_back(&observation);}
        if (near_persistent >= options_.confirmation_count) {
          return accept("single_persistent", single_persistent);
        }
        persistent_votes.push_back(&observation);
      }
    }
  }
  if (strong_votes.size() >= criteria.strong_count && views(strong_votes)) {
    return accept("strong_views", strong_votes);
  }
  if (persistent_votes.size() >= options_.confirmation_count && views(persistent_votes)) {
    return accept("persistent_views", persistent_votes);
  }
  return votes.size() >= options_.confirmation_count && views(votes) ?
    accept("ordinary_views", votes) : nullptr;
}

void TrackStore::write_confirmation_diagnostics(
  std::ostream & out, const Track & track, std::int64_t stamp) const
{
  ConfirmationEvidence details;
  const auto reason = confirmation_reason(track, &details);
  if (!reason) {return;}
  out << "confirmation_decision " << stamp << ' ' << track.id << " reason=" << reason <<
    " geometry=" << details.geometry << " qualifying=" << details.qualifying.size() <<
    " viewpoint_witnesses=" << details.viewpoints.size() << '\n';
  if (const auto uncertainty = grouped_uncertainty(details.qualifying, track.mean)) {
    const auto & p = uncertainty->covariance;
    out << "confirmation_covariance " << stamp << ' ' << track.id << " groups=" <<
      uncertainty->groups << " major_axis_sigma_m=" << major_axis_uncertainty(p) <<
      " xx=" << p.xx << " xy=" << p.xy << " yy=" << p.yy << '\n';
  }
  if (details.viewpoints.size() == 2) {
    const auto & first = details.viewpoints[0]->camera_position;
    const auto & second = details.viewpoints[1]->camera_position;
    const double first_bearing = std::atan2(first.y - track.mean.y, first.x - track.mean.x);
    const double second_bearing = std::atan2(second.y - track.mean.y, second.x - track.mean.x);
    const double pi = std::acos(-1.);
    const double angle = std::abs(std::remainder(first_bearing - second_bearing, 2. * pi));
    out << "confirmation_baseline " << stamp << ' ' << track.id <<
      " bearing_change_deg=" << angle * 180. / pi <<
      " lateral_m=" << std::min(horizontal_distance(first, track.mean),
      horizontal_distance(second, track.mean)) * std::sin(angle) <<
      " translation_m=" << horizontal_distance(first, second) << '\n';
  }
  for (const auto * observation : details.qualifying) {
    const auto covariance = measurement_covariance(*observation);
    const auto & depth = observation->depth;
    const double x = observation->camera_position.x - track.mean.x;
    const double y = observation->camera_position.y - track.mean.y;
    out << "confirmation_vote " << stamp << ' ' << track.id << ' ' << observation->stamp << ' ' <<
      observation->frame_ordinal << " depth_m=" << depth.depth.value_or(0.) <<
      " confidence=" << observation->confidence << " selected_mad_m=" << depth.selected_mad <<
      " selected_pixels=" << depth.selected_pixels << " sampled_pixels=" << depth.total <<
      " box_width_px=" << observation->box.width << " covariance_xx=" << covariance.xx <<
      " covariance_xy=" << covariance.xy << " covariance_yy=" << covariance.yy <<
      " transverse_sigma_m=" << transverse_uncertainty(*observation) <<
      " bearing_deg=" << std::atan2(y, x) * 180. / std::acos(-1.) <<
      " range_m=" << std::hypot(x, y) << " position_residual_m=" <<
      horizontal_distance(observation->position, track.mean) <<
      " viewing_range_m=" << viewing_range(*observation) << " viewpoint_witness=" <<
      (std::find(details.viewpoints.begin(), details.viewpoints.end(), observation) !=
        details.viewpoints.end()) << '\n';
  }
}

std::vector<ClassificationAssessment> TrackStore::classify_all() const
{
  std::vector<ClassificationAssessment> result(tracks_.size());
  std::vector<std::size_t> quality(tracks_.size());
  std::vector<std::size_t> bearings(tracks_.size());
  const auto & policy = options_.suppression;
  const bool adaptive = policy.enabled && policy.lateral_uncertainty_pixels > 0.;
  std::vector<std::vector<const Observation *>> qualified(tracks_.size());
  std::vector<std::size_t> candidates;
  for (std::size_t index = 0; index < tracks_.size(); ++index) {
    auto votes = quality_observations(tracks_[index], options_.confirmation);
    quality[index] = votes.size();
    bearings[index] = independent_bearings(
      tracks_[index], votes, options_.suppression.bearing_separation_rad);
    result[index].quality_support = quality[index];
    result[index].independent_bearings = bearings[index];
    if (adaptive) {qualified[index] = std::move(votes);}
    if (map_bounds_ && !map_bounds_->contains(tracks_[index].mean)) {
      result[index].reason = "outside_map_bounds";
    } else if (confirmation_reason(tracks_[index])) {
      candidates.push_back(index);
    }
  }
  std::sort(candidates.begin(), candidates.end(), [&](std::size_t first, std::size_t second) {
      if (quality[first] != quality[second]) {return quality[first] > quality[second];}
      if (tracks_[first].observations != tracks_[second].observations) {
        return tracks_[first].observations > tracks_[second].observations;
      }
      return tracks_[first].id < tracks_[second].id;
    });

  std::vector<std::size_t> accepted;
  for (const auto index : candidates) {
    auto & assessment = result[index];
    assessment.classification = TrackClassification::confirmed;
    assessment.reason = options_.suppression.enabled ? "no_established_neighbor" :
      "suppression_disabled";
    if (options_.suppression.enabled) {
      bool saw_neighbor = false;
      const double radius = adaptive ? lateral_neighborhood(qualified[index], policy) :
        policy.neighborhood_m;
      for (const auto source : accepted) {
        if (quality[source] < options_.suppression.established_quality_support) {continue;}
        const auto distance = horizontal_distance(tracks_[index].mean, tracks_[source].mean);
        if (distance > radius) {continue;}
        const bool requires_lateral_evidence = adaptive && distance > merge_distance_;
        saw_neighbor = true;
        const auto together = simultaneous_frames(tracks_[index], tracks_[source]);
        const double ratio = quality[source] == 0 ? 1.0 :
          static_cast<double>(quality[index]) / quality[source];
        assessment.influenced_by = tracks_[source].id;
        assessment.neighbor_distance = distance;
        assessment.evaluation_radius = radius;
        assessment.neighbor_quality_support = quality[source];
        assessment.support_ratio = ratio;
        assessment.simultaneous_frames = together;
        if (together >= options_.suppression.distinct_simultaneous_frames) {
          assessment.reason = "simultaneous_distinct";
          continue;
        }
        if (bearings[index] >= options_.suppression.independent_bearings) {
          assessment.reason = "independent_bearings";
          continue;
        }
        if (requires_lateral_evidence && (bearings[source] < policy.independent_bearings ||
          !predominantly_lateral(tracks_[index], tracks_[source], qualified[index],
          policy.maximum_radial_offset_m)))
        {
          assessment.reason = "insufficient_lateral_evidence";
          continue;
        }
        if (!requires_lateral_evidence && quality[index] >= policy.nearby_quality_support) {
          assessment.reason = "absolute_support";
          continue;
        }
        if (ratio > options_.suppression.maximum_support_ratio) {
          assessment.reason = "relative_support";
          continue;
        }
        assessment.classification = TrackClassification::suppressed;
        assessment.reason = "weak_secondary";
        break;
      }
      if (!saw_neighbor) {assessment.influenced_by.reset();}
    }
    if (assessment.classification == TrackClassification::confirmed) {accepted.push_back(index);}
  }
  return result;
}

ClassificationAssessment TrackStore::classify(const Track & track) const
{
  const auto assessments = classify_all();
  for (std::size_t index = 0; index < tracks_.size(); ++index) {
    if (&tracks_[index] == &track || tracks_[index].id == track.id) {return assessments[index];}
  }
  throw std::invalid_argument("track does not belong to this store");
}

bool TrackStore::is_confirmed(const Track & track) const
{
  return classify(track).classification == TrackClassification::confirmed;
}

Weighting parse_weighting(const std::string & name)
{
  if (name == "uniform") {return Weighting::uniform;}
  if (name == "depth_quality") {return Weighting::depth_quality;}
  if (name == "depth_confidence") {return Weighting::depth_confidence;}
  throw std::invalid_argument("weighting must be uniform, depth_quality, or depth_confidence");
}

ViewpointAssessment parse_viewpoint_assessment(const std::string & name)
{
  if (name == "legacy") {return ViewpointAssessment::legacy;}
  if (name == "angular") {return ViewpointAssessment::angular;}
  if (name == "angular_lateral") {return ViewpointAssessment::angular_lateral;}
  if (name == "uncertainty_lateral") {return ViewpointAssessment::uncertainty_lateral;}
  if (name == "resolved_lateral") {return ViewpointAssessment::resolved_lateral;}
  if (name == "resolved") {return ViewpointAssessment::resolved;}
  throw std::invalid_argument("invalid viewpoint assessment: " + name);
}

SingleViewAssessment parse_single_view_assessment(const std::string & name)
{
  if (name == "optical_depth") {return SingleViewAssessment::optical_depth;}
  if (name == "range") {return SingleViewAssessment::range;}
  if (name == "uncertainty") {return SingleViewAssessment::uncertainty;}
  if (name == "range_uncertainty") {return SingleViewAssessment::range_uncertainty;}
  throw std::invalid_argument("invalid single-view assessment: " + name);
}

AngularUncertainty parse_angular_uncertainty(const std::string & name)
{
  if (name == "none") {return AngularUncertainty::none;}
  if (name == "pair") {return AngularUncertainty::pair;}
  if (name == "grouped") {return AngularUncertainty::grouped;}
  throw std::invalid_argument("invalid angular uncertainty assessment: " + name);
}

void write_observation(std::ostream & out, const Observation & o)
{
  out << "obs " << o.stamp << ' ' << o.position.x << ' ' << o.position.y << ' ' << o.position.z <<
    ' ' << o.confidence << ' ' << o.box.center_x << ' ' << o.box.center_y << ' ' << o.box.width <<
    ' ' << o.box.height << ' ' << o.depth.valid << ' ' << o.depth.total << ' ' << o.depth.median <<
    ' ' << o.depth.mad << ' ' << o.depth.selected_pixels << ' ' << o.depth.selected_mad <<
    ' ' << o.depth.depth.value_or(0.0) << ' ' << o.camera_position.x << ' ' <<
    o.camera_position.y << ' ' << o.camera_position.z << ' ' << o.projected_width <<
    ' ' << o.projected_height;
  if (o.projection) {
    out << ' ' << o.projection->image_width << ' ' << o.projection->image_height;
    for (double value : o.projection->x) {out << ' ' << value;}
    for (double value : o.projection->y) {out << ' ' << value;}
  }
  out << '\n';
}

bool read_observation(std::istream & in, Observation & o)
{
  double depth;
  if (!(in >> o.stamp >> o.position.x >> o.position.y >> o.position.z >> o.confidence >>
    o.box.center_x >> o.box.center_y >> o.box.width >> o.box.height >> o.depth.valid >>
    o.depth.total >> o.depth.median >> o.depth.mad >> o.depth.selected_pixels >>
    o.depth.selected_mad >> depth >> o.camera_position.x >> o.camera_position.y >>
    o.camera_position.z))
  {
    return false;
  }
  o.depth.depth = depth > 0 ? std::optional<double>(depth) : std::nullopt;
  o.projected_width = o.projected_height = 0.;
  o.projection.reset();
  in >> std::ws;
  if (in.eof()) {return true;}
  if (!(in >> o.projected_width >> o.projected_height)) {return false;}
  in >> std::ws;
  if (in.eof()) {return true;}
  HorizontalProjection projection;
  if (!(in >> projection.image_width >> projection.image_height)) {return false;}
  for (auto & value : projection.x) {if (!(in >> value)) {return false;}}
  for (auto & value : projection.y) {if (!(in >> value)) {return false;}}
  in >> std::ws;
  if (!in.eof() || !projection.valid()) {return false;}
  o.projection = projection;
  return true;
}

}  // namespace warehouse_search
