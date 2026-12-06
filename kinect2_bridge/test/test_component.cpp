// SPDX-License-Identifier: Apache-2.0

#include <class_loader/class_loader.hpp>
#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/node_factory.hpp>

TEST(KinectComponent, FailedConstructionCanUnloadAndReloadAlongsideAnotherNode)
{
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  rclcpp::NodeOptions options;
  options.context(context);
  auto neighbor = std::make_shared<rclcpp::Node>("component_failure_neighbor", options);

  // Exercise startup and its failure cleanup before a device can be claimed.
  options.append_parameter_override("queue_size", 0);
  options.append_parameter_override("sensor", std::string("nonexistent-test-sensor"));
  for(int attempt = 0; attempt < 2; ++attempt)
  {
    SCOPED_TRACE(attempt);
    options.automatically_declare_parameters_from_overrides(attempt == 1);
    class_loader::ClassLoader loader(KINECT_COMPONENT_LIBRARY);
    auto factory = loader.createInstance<rclcpp_components::NodeFactory>(
        "rclcpp_components::NodeFactoryTemplate<kinect2_bridge::Kinect2BridgeComponent>");
    ASSERT_TRUE(factory);
    try
    {
      factory->create_node_instance(options);
      FAIL() << "Invalid queue size accepted";
    }
    catch(const rclcpp::exceptions::ParameterAlreadyDeclaredException &error)
    {
      FAIL() << "Component failed before startup validation: " << error.what();
    }
    catch(const std::runtime_error &)
    {
      // The bridge reports the initialization failure to the component manager.
    }
    factory.reset();
    EXPECT_EQ(0, loader.unloadLibrary());
    EXPECT_FALSE(loader.isLibraryLoaded());
    EXPECT_TRUE(neighbor->get_node_base_interface()->get_context()->is_valid());
  }
  context->shutdown("test finished");
}
