#include <QApplication>
#include <rclcpp/rclcpp.hpp>
#include "openarmx_motor_load_panel/motor_load_panel.hpp"
int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  QApplication app(argc,argv);
  QTimer shutdown_timer;
  QObject::connect(&shutdown_timer,&QTimer::timeout,[&](){if (!rclcpp::ok()) app.quit();});
  shutdown_timer.start(100);
  int code=0;
  {
    openarmx_motor_load_panel::MotorLoadPanel panel;
    panel.setWindowTitle(QStringLiteral("OpenArmX 电机状态与负载监控"));
    panel.onInitialize();panel.resize(1000,850);panel.show();
    code=app.exec();
  }
  rclcpp::shutdown();return code;
}
