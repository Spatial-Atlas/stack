#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <optional>
#include <string>
#include <vector>

#include <boost/program_options.hpp>

#include <slam/file_handling/GeodeticMapConverter.hpp>
#include <wayfinder_api/parsing_utils.hpp>

using GeodeticMapConverter = spatial_atlas::slam::file_handling::GeodeticMapConverter;
using ConversionOptions = GeodeticMapConverter::ConversionOptions;

std::optional<ConversionOptions> parseArguments(const int argc, char** argv) {
  namespace po = boost::program_options;

  ConversionOptions options;
  std::string inputPathStr;
  std::string outputPathStr;
  std::string offsetFilePathStr;
  std::string utmZoneStr;
  std::vector<std::string> tEnuMapValues;

  po::options_description visibleOptions("Options");
  visibleOptions.add_options()("help,h", "Show this help message")("compute-offset", po::bool_switch(&options.computeOffset_),
                                                                   "Compute the offset from the point cloud centroid")(
      "offset-file", po::value<std::string>(&offsetFilePathStr), "Read the offset from a file containing x y z")(
      "t_enu_map", po::value<std::vector<std::string>>(&tEnuMapValues)->multitoken(),
      "Translation component of T_enu_map. Supported formats: x y z or x,y,z")(
      "utm-zone", po::value<std::string>(&utmZoneStr), "UTM zone of the offset file, for example 32N or 1S")(
      "apply-offset-to-point-cloud", po::bool_switch(&options.applyOffsetToPointCloud_),
      "Apply the selected offset to point coordinates")(
      "map-resolution-meters", po::value<float>(&options.mapResolutionMeters_)->default_value(options.mapResolutionMeters_),
      "Map resolution in meters")("map-side-length-meters",
                                  po::value<float>(&options.mapSideLengthMeters_)->default_value(options.mapSideLengthMeters_),
                                  "Map side length in meters");

  po::options_description allOptions("Allowed options");
  allOptions.add_options()("input_map_file", po::value<std::string>(&inputPathStr)->required(), "Input map file")(
      "output_map_file", po::value<std::string>(&outputPathStr)->required(), "Output map file");
  allOptions.add(visibleOptions);

  po::positional_options_description positionalOptions;
  positionalOptions.add("input_map_file", 1);
  positionalOptions.add("output_map_file", 1);

  po::variables_map variablesMap;
  try {
    const int commandLineStyle = po::command_line_style::default_style & ~po::command_line_style::allow_short;
    po::store(po::command_line_parser(argc, argv).options(allOptions).positional(positionalOptions).style(commandLineStyle).run(),
              variablesMap);
    if (variablesMap.count("help") != 0U) {
      std::cout << "Usage: " << argv[0]
                << " <input_map_file> <output_map_file> [--compute-offset | --offset-file <offset_file>]"
                   " [--t_enu_map <x> <y> <z> | --t_enu_map <x,y,z>]"
                   " [--utm-zone <zone>] [--map-resolution-meters <meters>] [--map-side-length-meters <meters>]"
                << std::endl
                << std::endl
                << visibleOptions << std::endl;
      return std::nullopt;
    }

    po::notify(variablesMap);
  } catch (const std::exception& exception) {
    std::cerr << "Argument parsing error: " << exception.what() << std::endl;
    std::cerr << "Usage: " << argv[0]
              << " <input_map_file> <output_map_file> [--compute-offset | --offset-file <offset_file>]"
                 " [--t_enu_map <x> <y> <z> | --t_enu_map <x,y,z>]"
                 " [--utm-zone <zone>] [--map-resolution-meters <meters>] [--map-side-length-meters <meters>]"
              << std::endl;
    std::cerr << visibleOptions << std::endl;
    return std::nullopt;
  }

  if (options.computeOffset_ && !offsetFilePathStr.empty()) {
    std::cerr << "Please provide only one of --compute-offset or --offset-file." << std::endl;
    return std::nullopt;
  }

  if (!utmZoneStr.empty() && utmZoneStr.size() < 2U) {
    std::cerr << "Invalid UTM zone specification: '" << utmZoneStr << "'." << std::endl;
    return std::nullopt;
  }
  options.inputPath_ = inputPathStr;
  options.outputPath_ = outputPathStr;
  options.offsetFilePath_ = offsetFilePathStr.empty() ? std::nullopt : std::optional<std::filesystem::path>{offsetFilePathStr};
  if (!tEnuMapValues.empty()) {
    const auto parsedT_enu_map = spatial_atlas::wayfinder_api::parsing_utils::parseVector3Argument(tEnuMapValues);
    if (!parsedT_enu_map.has_value()) {
      std::cerr << "Invalid --t_enu_map. Examples: --t_enu_map 0.0 0.0 -90.0 or --t_enu_map=0.0,0.0,-90.0." << std::endl;
      return std::nullopt;
    }
    options.t_enu_map_ = parsedT_enu_map.value();
  }
  options.utmZone_ = utmZoneStr.empty() ? std::nullopt : std::optional<std::string>{utmZoneStr};
  return options;
}

int main(int argc, char** argv) {
  // Parse options
  const auto parsedArguments = parseArguments(argc, argv);
  if (!parsedArguments.has_value()) {
    return EXIT_FAILURE;
  }
  const ConversionOptions options{parsedArguments.value()};

  // Convert map file
  GeodeticMapConverter mapConverter;
  const auto conversionResult = mapConverter.convertMapFile(options);
  if (!conversionResult.has_value()) {
    std::cerr << "Failed to convert map from '" << options.inputPath_ << "' to '" << options.outputPath_
              << "': " << conversionResult.error().details_ << std::endl;
    return EXIT_FAILURE;
  }

  std::cout << "Converted map from '" << options.inputPath_ << "' to '" << options.outputPath_ << "'." << std::endl;
  std::cout << conversionResult.value() << std::endl;
  return EXIT_SUCCESS;
}
