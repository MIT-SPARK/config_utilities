#include <stdexcept>
#include <string>
#include <vector>

#include <config_utilities/config.h>
#include <config_utilities/parsing/yaml.h>
#include <config_utilities/validation.h>

namespace consumer {

struct Settings {
  std::string label = "default";
  int count = 1;
  std::vector<double> weights = {1.0};
};

void declare_config(Settings& settings) {
  config::name<Settings>();
  config::field(settings.label, "label");
  config::field(settings.count, "count");
  config::field(settings.weights, "weights");
  config::check(settings.count, config::GT, 0, "count");
}

}  // namespace consumer

int main() {
  const auto input = YAML::Load("{label: installed, count: 4, weights: [2.5, 3.5]}");
  const auto settings = config::fromYaml<consumer::Settings>(input);
  const std::vector<double> expected_weights = {2.5, 3.5};
  if (!config::isValid(settings) || settings.label != "installed" || settings.count != 4 ||
      settings.weights != expected_weights) {
    throw std::runtime_error("Installed configuration parsing or validation failed");
  }

  const auto output = config::toYaml(settings);
  if (output["label"].as<std::string>() != "installed" || output["count"].as<int>() != 4 ||
      output["weights"].as<std::vector<double>>() != expected_weights) {
    throw std::runtime_error("Installed configuration serialization failed");
  }

  return 0;
}
