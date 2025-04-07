// Fictional automotive fan controller for software-only testing.
// Each line is a temperature in degrees Celsius or NA for a missing reading.
#include <iostream>
#include <string>

int main() {
    bool fan = false;
    std::string sample;
    while (std::cin >> sample) {
        const bool missing = sample == "NA";
        const int temperature = missing ? 0 : std::stoi(sample);
        const bool fault = missing || temperature < -40 || temperature > 150;
        if (fault || temperature >= 95) {
            fan = true;
        } else if (temperature <= 90) {
            fan = false;
        }
        std::cout << fan << ' ' << fault << '\n';
    }
}
