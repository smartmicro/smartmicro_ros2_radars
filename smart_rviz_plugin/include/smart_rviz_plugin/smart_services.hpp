#ifndef SMART_RVIZ_PLUGIN__SMART_SERVICES_HPP_
#define SMART_RVIZ_PLUGIN__SMART_SERVICES_HPP_

#include <QComboBox>
#include <QDir>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QTabWidget>
#include <QTableWidget>
#include <QTextEdit>
#include <QVBoxLayout>
#include <QWidget>
#include <QFormLayout>
#include <cstdint>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <vector>

#include "umrr_ros2_msgs/srv/send_command.hpp"
#include "umrr_ros2_msgs/srv/set_mode.hpp"
#include "umrr_ros2_msgs/srv/get_status.hpp"
#include "umrr_ros2_msgs/srv/get_mode.hpp"

namespace smart_rviz_plugin
{
///
/// @brief      The class for the sending instructions to the sensors.
///
/// This class provides a graphical user interface (GUI) panel for sending
/// instructions to the sensor within the RViz environment. It extends the
/// rviz_common::Panel class and includes functionalities for viewing, recording
/// sensor data and sending instructions to the sensor.
///
class SmartRadarService : public rviz_common::Panel
{
  Q_OBJECT

public:
  /// @brief      Constructor for the SmartRadarService class.
  /// @param      parent  The parent widget. Defaults to nullptr.
  explicit SmartRadarService(QWidget * parent = nullptr);

private slots:
  /// @brief      Slot function to send a parameter instruction to the sensor.
  void on_send_param();

  /// @brief      Slot function to send a command instruction to the sensor.
  void on_send_command();

  /// @brief      Slot function to send a status instruction to the sensor.
  void on_get_status();

  /// @brief      Slot function to display instruction set of selected sensor model.
  /// @param      index The index of the selected file in the combo box.
  void on_file_selected(int index);

  /// @brief      Slot function to handle param selection from the table.
  void on_param_selection();
  
  /// @brief      Slot function to handle command selection from the table.
  void on_command_selection();

  /// @brief      Slot function to handle status selection from the table.
  void on_status_selection();
  
private:
  /// @brief      Initializes the panel's components.
  void initialize();

  /// @brief      Initializes the ROS2 client.
  void setup_ros_clients();

  /// @brief      Create widgets for the plugin.
  void create_widgets();
  
  /// @brief      Create layout.
  void setup_layout();

  /// @brief      Set up the connections based on activity.
  void setup_connections();

  /// @brief      Read parameters from user interface json file.
  void read_param_json_data();

  /// @brief      Read commands from user interface json file.
  void read_command_json_data();

  /// @brief      Read statuses from user interface json file.
  void read_status_json_data();

  /// @brief      Populates the table with the available user interface files.
  void populate_file_menu();

  bool read_parameter_target(uint32_t & sensor_id);
  bool read_element_index(bool & has_index, uint16_t & index);
  void add_parameter_to_batch();
  void remove_parameter_from_batch();
  void update_parameter_batch_buttons();
  void send_parameter_batch();
  void submit_parameter_write(
    const umrr_ros2_msgs::srv::SetMode::Request::SharedPtr & request,
    const QString & submission);
  void submit_parameter_read(
    const umrr_ros2_msgs::srv::GetMode::Request::SharedPtr & request,
    const QString & submission);

  umrr_ros2_msgs::srv::SetMode::Request parameter_batch;
  bool parameter_batch_is_write{true};
  QTableWidget * parameter_batch_table{nullptr};
  QPushButton * add_parameter_batch_button{nullptr};
  QPushButton * remove_parameter_batch_button{nullptr};
  QPushButton * send_parameter_batch_button{nullptr};

  struct StatusRead
  {
    QString section;
    QString name;
    uint32_t sensor_id;
    uint8_t type;
  };

  bool read_status_form(StatusRead & read);
  void reset_status_tab();
  void add_status_to_batch();
  void remove_status_from_batch();
  void update_status_batch_buttons();
  void send_status_batch();
  void submit_status_reads(const std::vector<StatusRead> & reads);

  std::vector<StatusRead> status_batch;
  QTableWidget * status_batch_table{nullptr};
  QPushButton * add_status_batch_button{nullptr};
  QPushButton * remove_status_batch_button{nullptr};
  QPushButton * send_status_batch_button{nullptr};

  // File paths
  const QString current_directory = QDir::currentPath();
  QString param_json_file_path;
  QString command_json_file_path;
  QString status_json_file_path;

  // Layout components
  QVBoxLayout * main_layout{nullptr};
  QTabWidget * tab_widget{nullptr};
  QWidget * param_tab{nullptr};
  QWidget * command_tab{nullptr};
  QWidget * status_tab{nullptr};

  // Parameter input fields
  QLineEdit * param_name_line_edit{nullptr};
  QLineEdit * param_value_line_edit{nullptr};
  QLineEdit * param_element_index{nullptr};
  QLineEdit * param_sensor_id{nullptr};
  QLineEdit * param_section_name{nullptr};
  
  // Command input fields
  QLineEdit * command_name_line_edit{nullptr};
  //QLineEdit * command_comment_line_edit{nullptr};
  QLineEdit * command_sensor_id{nullptr};
  QLineEdit * command_value_line_edit{nullptr};
  QLineEdit * command_section_name{nullptr};

  // Status input fields
  QLineEdit * status_name_line_edit{nullptr};
  QLineEdit * status_sensor_id{nullptr};
  QLineEdit * status_section_name{nullptr};

  // Buttons
  QPushButton * send_param_button{nullptr};
  QPushButton * send_command_button{nullptr};
  QPushButton * send_status_button{nullptr};
  
  // Tables and combo boxes
  QTableWidget * param_table_widget{nullptr};
  QTableWidget * command_table_widget{nullptr};
  QTableWidget * status_table_widget{nullptr};
  QTextEdit * response_text_edit{nullptr};
  QComboBox * file_selector_combo_box{nullptr};
  QComboBox * param_value_type{nullptr};
  QComboBox * status_value_type{nullptr};
  QComboBox * param_action_combo{nullptr};

  // Forms
  QFormLayout * param_form{nullptr};
  QFormLayout * command_form{nullptr};
  QFormLayout * status_form{nullptr};

  // ROS2 components
  rclcpp::Node::SharedPtr client_node;
  rclcpp::Client<umrr_ros2_msgs::srv::SetMode>::SharedPtr mode_client;
  rclcpp::Client<umrr_ros2_msgs::srv::SendCommand>::SharedPtr command_client;
  rclcpp::Client<umrr_ros2_msgs::srv::GetStatus>::SharedPtr status_client;
  rclcpp::Client<umrr_ros2_msgs::srv::GetMode>::SharedPtr get_param_client;

  // Constants
  static constexpr auto SERVICE_AVAILABILITY_TIMEOUT = std::chrono::seconds(2);
};
}  // namespace smart_rviz_plugin

#endif  // SMART_RVIZ_PLUGIN__SMART_SERVICES_HPP_
