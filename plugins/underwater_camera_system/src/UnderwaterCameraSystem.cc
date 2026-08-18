#include <algorithm>
#include <cmath>
#include <cstring>
#include <iostream>
#include <mutex>
#include <string>
#include <vector>

#include <gz/msgs/image.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

namespace auv
{
class UnderwaterCameraSystem:
    public gz::sim::System,
    public gz::sim::ISystemConfigure
{
  public:
    void Configure(
        const gz::sim::Entity &,
        const std::shared_ptr<const sdf::Element> &_sdf,
        gz::sim::EntityComponentManager &,
        gz::sim::EventManager &) override
    {
      this->imageTopic = Get<std::string>(_sdf, "image_topic",
          "/underwater_camera/image");
      this->depthTopic = Get<std::string>(_sdf, "depth_topic",
          "/underwater_camera/depth_image");
      this->outputTopic = Get<std::string>(_sdf, "output_topic",
          "/underwater_camera/simulated_image");

      this->attenuationR = Get<double>(_sdf, "attenuationR", 0.8);
      this->attenuationG = Get<double>(_sdf, "attenuationG", 0.5);
      this->attenuationB = Get<double>(_sdf, "attenuationB", 0.2);

      this->backgroundR = ClampByte(Get<int>(_sdf, "backgroundR", 85));
      this->backgroundG = ClampByte(Get<int>(_sdf, "backgroundG", 107));
      this->backgroundB = ClampByte(Get<int>(_sdf, "backgroundB", 47));

      this->maxRange = Get<double>(_sdf, "max_range", 20.0);

      this->publisher =
          this->node.Advertise<gz::msgs::Image>(this->outputTopic);

      if (!this->publisher)
      {
        std::cerr << "[UnderwaterCameraSystem] Failed to advertise "
                  << this->outputTopic << std::endl;
      }

      if (!this->node.Subscribe(
              this->depthTopic,
              &UnderwaterCameraSystem::OnDepth,
              this))
      {
        std::cerr << "[UnderwaterCameraSystem] Failed to subscribe to "
                  << this->depthTopic << std::endl;
      }

      if (!this->node.Subscribe(
              this->imageTopic,
              &UnderwaterCameraSystem::OnImage,
              this))
      {
        std::cerr << "[UnderwaterCameraSystem] Failed to subscribe to "
                  << this->imageTopic << std::endl;
      }

      std::cout
          << "[UnderwaterCameraSystem] image:  " << this->imageTopic << '\n'
          << "[UnderwaterCameraSystem] depth:  " << this->depthTopic << '\n'
          << "[UnderwaterCameraSystem] output: " << this->outputTopic << '\n'
          << "[UnderwaterCameraSystem] attenuation RGB: "
          << this->attenuationR << ", "
          << this->attenuationG << ", "
          << this->attenuationB << '\n'
          << "[UnderwaterCameraSystem] background RGB: "
          << static_cast<int>(this->backgroundR) << ", "
          << static_cast<int>(this->backgroundG) << ", "
          << static_cast<int>(this->backgroundB) << std::endl;
    }

  private:
    template<typename T>
    static T Get(
        const std::shared_ptr<const sdf::Element> &_sdf,
        const std::string &_name,
        const T &_default)
    {
      if (_sdf && _sdf->HasElement(_name))
        return _sdf->Get<T>(_name);
      return _default;
    }

    static unsigned char ClampByte(int _value)
    {
      return static_cast<unsigned char>(
          std::clamp(_value, 0, 255));
    }

    static unsigned char Blend(
        unsigned char _input,
        unsigned char _background,
        double _attenuation,
        double _distance)
    {
      // Beer-Lambert transmission:
      // T(d) = exp(-beta*d)
      //
      // A simple backscatter / veiling-light term then drives the
      // observed colour toward the configured water background:
      //
      // I_out = I_in*T + B*(1-T)
      const double transmission =
          std::exp(-std::max(0.0, _attenuation) *
                   std::max(0.0, _distance));

      const double result =
          static_cast<double>(_input) * transmission +
          static_cast<double>(_background) * (1.0 - transmission);

      return static_cast<unsigned char>(
          std::clamp(std::lround(result), 0L, 255L));
    }

    void OnDepth(const gz::msgs::Image &_msg)
    {
      const std::size_t count =
          static_cast<std::size_t>(_msg.width()) *
          static_cast<std::size_t>(_msg.height());

      if (count == 0)
        return;

      const std::size_t bytesNeeded = count * sizeof(float);

      if (_msg.data().size() < bytesNeeded)
      {
        if (!this->warnedDepthFormat)
        {
          std::cerr
              << "[UnderwaterCameraSystem] Depth image does not contain "
              << "width*height float32 values. Expected at least "
              << bytesNeeded << " bytes, got "
              << _msg.data().size() << "."
              << std::endl;
          this->warnedDepthFormat = true;
        }
        return;
      }

      std::vector<float> depth(count);
      std::memcpy(
          depth.data(),
          _msg.data().data(),
          bytesNeeded);

      std::lock_guard<std::mutex> lock(this->mutex);
      this->depth = std::move(depth);
      this->depthWidth = _msg.width();
      this->depthHeight = _msg.height();
      this->haveDepth = true;
    }

    void OnImage(const gz::msgs::Image &_msg)
    {
      if (_msg.width() == 0 || _msg.height() == 0)
        return;

      std::vector<float> localDepth;
      unsigned int localDepthWidth = 0;
      unsigned int localDepthHeight = 0;

      {
        std::lock_guard<std::mutex> lock(this->mutex);

        if (!this->haveDepth)
          return;

        localDepth = this->depth;
        localDepthWidth = this->depthWidth;
        localDepthHeight = this->depthHeight;
      }

      if (localDepthWidth != _msg.width() ||
          localDepthHeight != _msg.height())
      {
        if (!this->warnedSizeMismatch)
        {
          std::cerr
              << "[UnderwaterCameraSystem] RGB/depth dimensions differ: RGB "
              << _msg.width() << "x" << _msg.height()
              << ", depth " << localDepthWidth << "x"
              << localDepthHeight << "."
              << std::endl;
          this->warnedSizeMismatch = true;
        }
        return;
      }

      const std::size_t pixelCount =
          static_cast<std::size_t>(_msg.width()) *
          static_cast<std::size_t>(_msg.height());

      if (pixelCount == 0)
        return;

      const std::size_t bytesPerPixel =
          _msg.data().size() / pixelCount;

      if (bytesPerPixel < 3)
      {
        if (!this->warnedRgbFormat)
        {
          std::cerr
              << "[UnderwaterCameraSystem] RGB image has fewer than "
              << "3 bytes per pixel. Configure RGB_INT8 / R8G8B8."
              << std::endl;
          this->warnedRgbFormat = true;
        }
        return;
      }

      std::string outputData = _msg.data();

      for (std::size_t i = 0; i < pixelCount; ++i)
      {
        double d = static_cast<double>(localDepth[i]);

        // Invalid / infinite depth corresponds to open water. Treat it
        // as max range so it approaches the configured water colour.
        if (!std::isfinite(d) || d <= 0.0)
          d = this->maxRange;

        d = std::min(d, this->maxRange);

        const std::size_t base = i * bytesPerPixel;

        outputData[base + 0] = static_cast<char>(
            Blend(
                static_cast<unsigned char>(outputData[base + 0]),
                this->backgroundR,
                this->attenuationR,
                d));

        outputData[base + 1] = static_cast<char>(
            Blend(
                static_cast<unsigned char>(outputData[base + 1]),
                this->backgroundG,
                this->attenuationG,
                d));

        outputData[base + 2] = static_cast<char>(
            Blend(
                static_cast<unsigned char>(outputData[base + 2]),
                this->backgroundB,
                this->attenuationB,
                d));
      }

      gz::msgs::Image output = _msg;
      output.set_data(outputData);
      this->publisher.Publish(output);
    }

  private:
    gz::transport::Node node;
    gz::transport::Node::Publisher publisher;

    std::string imageTopic;
    std::string depthTopic;
    std::string outputTopic;

    double attenuationR{0.8};
    double attenuationG{0.5};
    double attenuationB{0.2};

    unsigned char backgroundR{85};
    unsigned char backgroundG{107};
    unsigned char backgroundB{47};

    double maxRange{20.0};

    std::mutex mutex;
    std::vector<float> depth;
    unsigned int depthWidth{0};
    unsigned int depthHeight{0};
    bool haveDepth{false};

    bool warnedDepthFormat{false};
    bool warnedRgbFormat{false};
    bool warnedSizeMismatch{false};
};
}

GZ_ADD_PLUGIN(
    auv::UnderwaterCameraSystem,
    gz::sim::System,
    auv::UnderwaterCameraSystem::ISystemConfigure)

GZ_ADD_PLUGIN_ALIAS(
    auv::UnderwaterCameraSystem,
    "auv::UnderwaterCameraSystem")
