#include "smart_rviz_plugin/smart_services.hpp"

#include <QRegularExpression>

#include <chrono>
#include <cstdlib>
#include <memory>

namespace smart_rviz_plugin
{
SmartRadarService::SmartRadarService(QWidget * parent) : rviz_common::Panel(parent)
{
  initialize();
}

void SmartRadarService::initialize()
{
  // Initialize ROS 2
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }

  setup_ros_clients();
  create_widgets();
  setup_layout();
  setup_connections();
}

void SmartRadarService::setup_ros_clients()
{
  client_node = rclcpp::Node::make_shared("smart_service_gui");
  mode_client = client_node->create_client<umrr_ros2_msgs::srv::SetMode>("smart_radar/set_radar_mode");
  command_client = client_node->create_client<umrr_ros2_msgs::srv::SendCommand>("smart_radar/send_command");
  status_client = client_node->create_client<umrr_ros2_msgs::srv::GetStatus>("/smart_radar/get_radar_status");
  get_param_client = client_node->create_client<umrr_ros2_msgs::srv::GetMode>("smart_radar/get_radar_mode");

  RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Client node created!");
}

void SmartRadarService::create_widgets()
{
  // Parameter tab widget
  param_name_line_edit = new QLineEdit(this);
  param_name_line_edit->setPlaceholderText("Enter parameter name");

  param_value_line_edit = new QLineEdit(this);
  param_value_line_edit->setPlaceholderText("Enter value");

  param_element_index = new QLineEdit(this);
  param_element_index->setPlaceholderText("Optional (0–65535)");
  param_element_index->setToolTip("Zero-based element index. Leave blank for the driver default.");

  param_sensor_id = new QLineEdit(this);
  param_sensor_id->setPlaceholderText("Enter sensor ID");

  param_section_name = new QLineEdit(this);
  param_section_name->setPlaceholderText("Enter param section name");

  param_action_combo = new QComboBox(this);
  param_action_combo->addItem("Write Parameter");
  param_action_combo->addItem("Read Parameter");
  
  param_value_type = new QComboBox(this);
  param_value_type->addItem("float32, (0)");
  param_value_type->addItem("uint32, (1)");
  param_value_type->addItem("uint16, (2)");
  param_value_type->addItem("uint8, (3)");

  send_param_button = new QPushButton("Send Parameter", this);
  add_parameter_batch_button = new QPushButton("Add Write to Batch", this);
  remove_parameter_batch_button = new QPushButton("Remove Selected", this);
  send_parameter_batch_button = new QPushButton("Send Write Batch", this);
  remove_parameter_batch_button->setEnabled(false);
  send_parameter_batch_button->setEnabled(false);
  parameter_batch_table = new QTableWidget(0, 6, this);
  parameter_batch_table->setHorizontalHeaderLabels(
    {"Sensor ID", "Section", "Parameter", "Type", "Value", "Element index"});
  parameter_batch_table->setEditTriggers(QAbstractItemView::NoEditTriggers);
  parameter_batch_table->setSelectionBehavior(QAbstractItemView::SelectRows);
  parameter_batch_table->setSelectionMode(QAbstractItemView::SingleSelection);
  param_table_widget = new QTableWidget(this);
  param_table_widget->setSelectionBehavior(QAbstractItemView::SelectRows);
  param_table_widget->setSelectionMode(QAbstractItemView::SingleSelection);

  // Command tab widgets
  command_name_line_edit = new QLineEdit(this);
  command_name_line_edit->setPlaceholderText("Enter command name");

  command_value_line_edit = new QLineEdit(this);
  command_value_line_edit->setPlaceholderText("Enter command value");
  
  command_sensor_id = new QLineEdit(this);
  command_sensor_id->setPlaceholderText("Enter sensor ID");

  command_section_name = new QLineEdit(this);
  command_section_name->setPlaceholderText("Enter command sectionn name");
  
  send_command_button = new QPushButton("Send Command", this);
  command_table_widget = new QTableWidget(this);
  command_table_widget->setSelectionBehavior(QAbstractItemView::SelectRows);
  command_table_widget->setSelectionMode(QAbstractItemView::SingleSelection);

  // Status tab widget
  status_name_line_edit = new QLineEdit(this);
  status_name_line_edit->setPlaceholderText("Enter status name");
  
  status_sensor_id = new QLineEdit(this);
  status_sensor_id->setPlaceholderText("Enter sensor ID");

  status_section_name = new QLineEdit(this);
  status_section_name->setPlaceholderText("Enter status section name");

  status_value_type = new QComboBox(this);
  status_value_type->addItem("uint32, (0)", QStringLiteral("u32"));
  status_value_type->addItem("uint16, (1)", QStringLiteral("u16"));
  status_value_type->addItem("uint8, (2)", QStringLiteral("u8"));
  status_value_type->addItem("int32, (3)", QStringLiteral("i32"));
  status_value_type->setCurrentIndex(-1);

  send_status_button = new QPushButton("Get Status", this);
  add_status_batch_button = new QPushButton("Add to Read Batch", this);
  remove_status_batch_button = new QPushButton("Remove Selected", this);
  send_status_batch_button = new QPushButton("Send Read Batch", this);
  status_batch_table = new QTableWidget(0, 4, this);
  status_batch_table->setHorizontalHeaderLabels({"Sensor ID", "Section", "Status", "Type"});
  status_batch_table->setEditTriggers(QAbstractItemView::NoEditTriggers);
  status_batch_table->setSelectionBehavior(QAbstractItemView::SelectRows);
  status_batch_table->setSelectionMode(QAbstractItemView::SingleSelection);
  update_status_batch_buttons();
  status_table_widget = new QTableWidget(this);
  status_table_widget->setEditTriggers(QAbstractItemView::NoEditTriggers);
  status_table_widget->setSelectionBehavior(QAbstractItemView::SelectRows);
  status_table_widget->setSelectionMode(QAbstractItemView::SingleSelection);
  
  // Create tabs
  tab_widget = new QTabWidget(this);
  param_tab = new QWidget(tab_widget);
  command_tab = new QWidget(tab_widget);
  status_tab = new QWidget(tab_widget);
  
  // Add dropdown menu for file selection
  file_selector_combo_box = new QComboBox(this);
  populate_file_menu();
  
  response_text_edit = new QTextEdit(this);
  response_text_edit->setReadOnly(true);
  response_text_edit->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
  response_text_edit->setFixedHeight(100);

}

void SmartRadarService::setup_layout()
{
  // Parameter tab layout
  QVBoxLayout * param_layout = new QVBoxLayout(param_tab);
  param_layout->setSpacing(10);
  param_layout->setContentsMargins(10, 10, 10, 10);

  QFormLayout * param_form = new QFormLayout();
  param_form->addRow("Action:", param_action_combo);
  param_form->addRow("Parameter Name:", param_name_line_edit);
  param_form->addRow("Section Name:", param_section_name); 
  param_form->addRow("Element index:", param_element_index);
  param_form->addRow("Value Type:", param_value_type);
  param_form->addRow("Value:", param_value_line_edit);
  param_form->addRow("Sensor ID:", param_sensor_id);

  param_layout->addWidget(param_table_widget);
  param_layout->addLayout(param_form);
  param_layout->addWidget(send_param_button);
  param_layout->addWidget(parameter_batch_table);
  auto * batch_buttons = new QHBoxLayout();
  batch_buttons->addWidget(add_parameter_batch_button);
  batch_buttons->addWidget(remove_parameter_batch_button);
  batch_buttons->addWidget(send_parameter_batch_button);
  param_layout->addLayout(batch_buttons);
  
  // Command tab widget
  QVBoxLayout * command_layout = new QVBoxLayout(command_tab);
  command_layout->setSpacing(10);
  command_layout->setContentsMargins(10, 10, 10, 10);

  QFormLayout * command_form = new QFormLayout();
  command_form->addRow("Command Name:", command_name_line_edit);
  command_form->addRow("Section Name:", command_section_name);
  command_form->addRow("Value:", command_value_line_edit);
  command_form->addRow("Sensor ID:", command_sensor_id);

  command_layout->addWidget(command_table_widget);
  command_layout->addLayout(command_form);
  command_layout->addWidget(send_command_button);

  // Status tab layout
  QVBoxLayout * status_layout = new QVBoxLayout(status_tab);
  status_layout->setSpacing(10);
  status_layout->setContentsMargins(10, 10, 10, 10);

  QFormLayout * status_form = new QFormLayout();
  status_form->addRow("Status Name:", status_name_line_edit);
  status_form->addRow("Section Name:", status_section_name);
  status_form->addRow("Value Type:", status_value_type);
  status_form->addRow("Sensor ID:", status_sensor_id);

  status_layout->addWidget(status_table_widget);
  status_layout->addLayout(status_form);
  status_layout->addWidget(send_status_button);
  status_layout->addWidget(status_batch_table);
  auto * status_batch_buttons = new QHBoxLayout();
  status_batch_buttons->addWidget(add_status_batch_button);
  status_batch_buttons->addWidget(remove_status_batch_button);
  status_batch_buttons->addWidget(send_status_batch_button);
  status_layout->addLayout(status_batch_buttons);

  // Add tabs to tab widget
  tab_widget->addTab(param_tab, "Parameter");
  tab_widget->addTab(command_tab, "Command");
  tab_widget->addTab(status_tab, "Status");

  // Main layout
  QVBoxLayout * main_layout = new QVBoxLayout(this);
  main_layout->setSpacing(10);
  main_layout->setContentsMargins(10, 10, 10, 10);

  main_layout->addWidget(file_selector_combo_box);
  main_layout->addWidget(tab_widget);
  main_layout->addWidget(response_text_edit);
}

void SmartRadarService::setup_connections()
{
  // Connect dropdown menu signal to slot
  connect(file_selector_combo_box, QOverload<int>::of(&QComboBox::activated), this, &SmartRadarService::on_file_selected);
  connect(file_selector_combo_box, QOverload<int>::of(&QComboBox::currentIndexChanged),
    param_element_index, &QLineEdit::clear);
  connect(file_selector_combo_box, QOverload<int>::of(&QComboBox::currentIndexChanged),
    this, &SmartRadarService::reset_status_tab);
  connect(param_name_line_edit, &QLineEdit::textChanged, param_element_index, &QLineEdit::clear);
  connect(param_section_name, &QLineEdit::textChanged, param_element_index, &QLineEdit::clear);
  connect(send_param_button, &QPushButton::clicked, this, &SmartRadarService::on_send_param);
  connect(add_parameter_batch_button, &QPushButton::clicked,
    this, &SmartRadarService::add_parameter_to_batch);
  connect(remove_parameter_batch_button, &QPushButton::clicked,
    this, &SmartRadarService::remove_parameter_from_batch);
  connect(send_parameter_batch_button, &QPushButton::clicked,
    this, &SmartRadarService::send_parameter_batch);
  connect(parameter_batch_table, &QTableWidget::itemSelectionChanged, this, [this]() {
    remove_parameter_batch_button->setEnabled(!parameter_batch_table->selectedItems().isEmpty());
  });
  connect(send_command_button, &QPushButton::clicked, this, &SmartRadarService::on_send_command);
  connect(send_status_button, &QPushButton::clicked, this, &SmartRadarService::on_get_status);
  connect(add_status_batch_button, &QPushButton::clicked,
    this, &SmartRadarService::add_status_to_batch);
  connect(remove_status_batch_button, &QPushButton::clicked,
    this, &SmartRadarService::remove_status_from_batch);
  connect(send_status_batch_button, &QPushButton::clicked,
    this, &SmartRadarService::send_status_batch);
  connect(status_batch_table, &QTableWidget::itemSelectionChanged,
    this, &SmartRadarService::update_status_batch_buttons);
  connect(param_table_widget, &QTableWidget::itemSelectionChanged, this, &SmartRadarService::on_param_selection);
  connect(command_table_widget, &QTableWidget::itemSelectionChanged, this, &SmartRadarService::on_command_selection);
  connect(status_table_widget, &QTableWidget::itemSelectionChanged, this, &SmartRadarService::on_status_selection);
  connect(param_action_combo, QOverload<int>::of(&QComboBox::currentIndexChanged),
    [this](int index) {
      // Disable value input when "Read Parameter"
      param_value_line_edit->setEnabled(index == 0);
      update_parameter_batch_buttons();
    });
}

void SmartRadarService::populate_file_menu()
{
  // Add file names to the dropdown menu
  file_selector_combo_box->clear();
  file_selector_combo_box->addItem("Choose Sensor Type");
  file_selector_combo_box->addItem("UMRR9F MSE");
  file_selector_combo_box->addItem("UMRR9F");
  file_selector_combo_box->addItem("UMRR9D");
  file_selector_combo_box->addItem("UMRRA4");
  file_selector_combo_box->addItem("UMRRA4 MSE");
  file_selector_combo_box->addItem("UMRRA1");
  file_selector_combo_box->addItem("UMRRA1/C1 (Time Slot)");
  file_selector_combo_box->addItem("UMRRA1/C1 (Serial Info)");
}

void SmartRadarService::on_param_selection()
{
  param_element_index->clear();
  QList<QTableWidgetItem*> selected = param_table_widget->selectedItems();
  if (!selected.isEmpty()) {
    int row = selected[0]->row();
    param_name_line_edit->setText(param_table_widget->item(row, 1)->text());
    param_section_name->setText(param_table_widget->item(row, 0)->text());

    QTableWidgetItem * type_item = param_table_widget->item(row, 3);
    if (type_item) {
      const QString type = type_item->text().trimmed().toLower();
      if (type == "f32" || type == "float" || type == "float32") {
        param_value_type->setCurrentIndex(0);
      } else if (type == "u32" || type == "uint32") {
        param_value_type->setCurrentIndex(1);
      } else if (type == "u16" || type == "uint16") {
        param_value_type->setCurrentIndex(2);
      } else if (type == "u8" || type == "uint8") {
        param_value_type->setCurrentIndex(3);
      }
    }
  }
}

void SmartRadarService::on_command_selection()
{
  QList<QTableWidgetItem*> selected = command_table_widget->selectedItems();
  if (!selected.isEmpty()) {
    int row = selected[0]->row();
    command_name_line_edit->setText(command_table_widget->item(row, 1)->text());
    command_section_name->setText(command_table_widget->item(row, 0)->text());
  }
}

void SmartRadarService::on_status_selection()
{
  QList<QTableWidgetItem*> selected = status_table_widget->selectedItems();
  if (!selected.isEmpty()) {
    int row = selected[0]->row();
    status_name_line_edit->setText(status_table_widget->item(row, 1)->text());
    status_section_name->setText(status_table_widget->item(row, 0)->text());

    const QString type = status_table_widget->item(row, 3)->text().trimmed().toLower();
    status_value_type->setCurrentIndex(status_value_type->findData(type));
  }
}

void SmartRadarService::reset_status_tab()
{
  status_table_widget->setRowCount(0);
  status_name_line_edit->clear();
  status_sensor_id->clear();
  status_section_name->clear();
  status_value_type->setCurrentIndex(-1);
  status_batch.clear();
  status_batch_table->setRowCount(0);
  update_status_batch_buttons();
}

void SmartRadarService::on_file_selected(int index)
{
  // Activation also reloads the current profile; clear Status before trying its file.
  reset_status_tab();

  // Update file paths based on selected file
  if (index == 0) {
    // Clear param tab
    param_table_widget->setRowCount(0);
    param_name_line_edit->clear();
    param_value_line_edit->clear();
    param_sensor_id->clear();
    param_section_name->clear();

    // Clear command tab
    command_table_widget->setRowCount(0);
    command_name_line_edit->clear();
    command_value_line_edit->clear();
    command_sensor_id->clear();
    command_section_name->clear();

    return;
  } 
  
  QString base_path = current_directory +
    "/src/smartmicro_ros2_radars/umrr_ros2_driver/smartmicro/user_interfaces/";
  
  switch (index) {
    case 1:
      param_json_file_path = base_path +
        "UserInterfaceUmrr9f_t169_mseV1.0.0/instructions/params/auto_interface_0dim.param";
      command_json_file_path = base_path +
        "UserInterfaceUmrr9f_t169_mseV1.0.0/instructions/command/auto_interface.command";
      status_json_file_path = base_path +
        "UserInterfaceUmrr9f_t169_mseV1.0.0/instructions/status/auto_interface.status";
      break;
    case 2:
      param_json_file_path = base_path +
        "UserInterfaceUmrr9f_t169_automotiveV4.0.0/instructions/params/auto_interface_0dim.param";
      command_json_file_path = base_path +
        "UserInterfaceUmrr9f_t169_automotiveV4.0.0/instructions/command/auto_interface.command";
      status_json_file_path = base_path +
        "UserInterfaceUmrr9f_t169_automotiveV4.0.0/instructions/status/auto_interface.status";
      break;
    case 3:
      param_json_file_path = base_path +
        "UserInterfaceUmrr9d_t152_automotiveV2.0.0/instructions/params/auto_interface_0dim.param";
      command_json_file_path = base_path +
        "UserInterfaceUmrr9d_t152_automotiveV2.0.0/instructions/command/auto_interface.command";
      status_json_file_path = base_path +
        "UserInterfaceUmrr9d_t152_automotiveV2.0.0/instructions/status/auto_interface.status";
      break;
    case 4:
      param_json_file_path = base_path +
        "UserInterfaceUmrra4_automotiveV2.0.0/instructions/params/auto_interface_0dim.param";
      command_json_file_path = base_path +
        "UserInterfaceUmrra4_automotiveV2.0.0/instructions/command/auto_interface.command";
      status_json_file_path = base_path +
        "UserInterfaceUmrra4_automotiveV2.0.0/instructions/status/auto_interface.status";
      break;
    case 5:
      param_json_file_path = base_path +
        "UserInterfaceUmrra4_mseV1.0.0/instructions/params/auto_interface_0dim.param";
      command_json_file_path = base_path +
        "UserInterfaceUmrra4_mseV1.0.0/instructions/command/auto_interface.command";
      status_json_file_path = base_path +
        "UserInterfaceUmrra4_mseV1.0.0/instructions/status/auto_interface.status";
      break;
    case 6:
      param_json_file_path = base_path +
        "user_interface_umrra1_t166_b_automotive_v4_0_0/instructions/params/auto_interface_rrm.param";
      command_json_file_path = base_path +
        "user_interface_umrra1_t166_b_automotive_v4_0_0/instructions/command/auto_interface_rrm.command";
      status_json_file_path = base_path +
        "user_interface_umrra1_t166_b_automotive_v4_0_0/instructions/status/auto_interface_rrm.status";
      break;
    case 7:
      param_json_file_path = base_path +
        "user_interface_umrra1_t166_b_automotive_v4_0_0/instructions/params/auto_interface_time_slot_config.param";
      command_json_file_path = base_path +
        "user_interface_umrra1_t166_b_automotive_v4_0_0/instructions/command/auto_interface_rrm.command";
      status_json_file_path = base_path +
        "user_interface_umrra1_t166_b_automotive_v4_0_0/instructions/status/auto_interface_rrm.status";
      break;
    case 8:
      param_json_file_path = base_path +
        "user_interface_umrrc1_t193_automotive_v1_0_0/instructions/params/auto_interface_rrm.param";
      command_json_file_path = base_path +
        "user_interface_umrrc1_t193_automotive_v1_0_0/instructions/command/auto_interface_rrm.command";
      status_json_file_path = base_path +
        "user_interface_umrrc1_t193_automotive_v1_0_0/instructions/status/s6000_sensor_serial_info.status";
      break;
    default:
      return;
  }

  read_param_json_data();
  read_command_json_data();
  read_status_json_data();
}

void SmartRadarService::read_command_json_data()
{
  QFile command_json_file(command_json_file_path);
  if (!command_json_file.open(QIODevice::ReadOnly)) {
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Parse Failed!");
    return;
  }

  QByteArray json_data = command_json_file.readAll();
  QJsonDocument doc(QJsonDocument::fromJson(json_data));
  QJsonObject json_object = doc.object();

  // Extract gloabl section name
  QString global_section_name = json_object["name"].toString();

  // Extract the "commands" array
  QJsonArray commands_array = json_object["commands"].toArray();

  // Set up table headers
  QStringList command_header_labels = {"Section", "Name", "Argument", "Comment"};
  command_table_widget->setColumnCount(4);
  command_table_widget->setHorizontalHeaderLabels(command_header_labels);

  // Populate the table with command data
  command_table_widget->setRowCount(commands_array.size());
  for (int i = 0; i < commands_array.size(); ++i) {
    QJsonObject command_object = commands_array[i].toObject();
    QString name = command_object["name"].toString();
    QString argument = command_object["argument"].toString();
    QString comment = command_object["comment"].toString();

    QTableWidgetItem * section_item = new QTableWidgetItem(global_section_name);
    QTableWidgetItem * name_item = new QTableWidgetItem(name);
    QTableWidgetItem * argument_item = new QTableWidgetItem(argument);
    QTableWidgetItem * comment_item = new QTableWidgetItem(comment);

    command_table_widget->setItem(i, 0, section_item);
    command_table_widget->setItem(i, 1, name_item);
    command_table_widget->setItem(i, 2, argument_item);
    command_table_widget->setItem(i, 3, comment_item);
  }
}

void SmartRadarService::read_param_json_data()
{
  QFile param_json_file(param_json_file_path);
  if (!param_json_file.open(QIODevice::ReadOnly)) {
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Parse Failed!");
    return;
  }

  QByteArray json_data = param_json_file.readAll();
  QJsonDocument doc(QJsonDocument::fromJson(json_data));
  QJsonObject json_object = doc.object();

  // Extract gloabl section name
  QString global_section_name = json_object["name"].toString();

  // Extract the "parameters" array
  QJsonArray params_array = json_object["parameters"].toArray();

  // Set up table headers
  QStringList param_header_labels = {"Section", "Name", "Comment", "Type"};
  param_table_widget->setColumnCount(4);
  param_table_widget->setHorizontalHeaderLabels(param_header_labels);

  // Populate the table with parameter data
  param_table_widget->setRowCount(params_array.size());
  for (int i = 0; i < params_array.size(); ++i) {
    QJsonObject param_object = params_array[i].toObject();
    QString name = param_object["name"].toString();
    QString comment = param_object["comment"].toString();
    QString type = param_object["type"].toString();

    QTableWidgetItem * section_item = new QTableWidgetItem(global_section_name);
    QTableWidgetItem * name_item = new QTableWidgetItem(name);
    QTableWidgetItem * comment_item = new QTableWidgetItem(comment);
    QTableWidgetItem * type_item = new QTableWidgetItem(type);

    param_table_widget->setItem(i, 0, section_item);
    param_table_widget->setItem(i, 1, name_item);
    param_table_widget->setItem(i, 2, comment_item);
    param_table_widget->setItem(i, 3, type_item);
  }
}

void SmartRadarService::read_status_json_data()
{
  QFile status_json_file(status_json_file_path);
  if (!status_json_file.open(QIODevice::ReadOnly)) {
    response_text_edit->append("<font color=\"red\">Error: Could not open Status metadata.</font>");
    return;
  }

  const QJsonDocument doc = QJsonDocument::fromJson(status_json_file.readAll());
  const QJsonObject json_object = doc.object();
  const QString global_section_name = json_object["name"].toString();
  if (status_json_file.error() != QFileDevice::NoError ||
    global_section_name.trimmed().isEmpty() || !json_object["status"].isArray())
  {
    response_text_edit->append("<font color=\"red\">Error: Invalid Status metadata.</font>");
    return;
  }
  const QJsonArray status_array = json_object["status"].toArray();

  // Set up table headers
  QStringList status_header_labels = {"Section", "Name", "Comment", "Type"};
  status_table_widget->setColumnCount(4);
  status_table_widget->setHorizontalHeaderLabels(status_header_labels);

  // Populate the table with status data
  status_table_widget->setRowCount(status_array.size());
  for (int i = 0; i < status_array.size(); ++i) {
    QJsonObject status_object = status_array[i].toObject();
    QString name = status_object["name"].toString();
    QString comment = status_object["comment"].toString();
    QString type = status_object["type"].toString();

    QTableWidgetItem * section_item = new QTableWidgetItem(global_section_name);
    QTableWidgetItem * name_item = new QTableWidgetItem(name);
    QTableWidgetItem * comment_item = new QTableWidgetItem(comment);
    QTableWidgetItem * type_item = new QTableWidgetItem(type);

    status_table_widget->setItem(i, 0, section_item);
    status_table_widget->setItem(i, 1, name_item);
    status_table_widget->setItem(i, 2, comment_item);
    status_table_widget->setItem(i, 3, type_item);
  }
}
 
bool SmartRadarService::read_parameter_target(uint32_t & sensor_id)
{
  const QString id_text = param_sensor_id->text().trimmed();
  static const QRegularExpression decimal(QStringLiteral("\\A[0-9]+\\z"));
  bool ok = false;
  sensor_id = id_text.toUInt(&ok, 10);
  if (!ok || !decimal.match(id_text).hasMatch()) {
    response_text_edit->append(
      "<font color=\"red\">Error: Sensor ID must be a whole number from 0 to 4294967295.</font>");
    return false;
  }
  return true;
}

bool SmartRadarService::read_element_index(bool & has_index, uint16_t & index)
{
  const QString index_text = param_element_index->text().trimmed();
  has_index = !index_text.isEmpty();
  bool index_ok = false;
  index = index_text.toUShort(&index_ok, 10);
  static const QRegularExpression decimal_index(QStringLiteral("\\A[0-9]+\\z"));
  if (has_index && (!index_ok || !decimal_index.match(index_text).hasMatch())) {
    response_text_edit->append(
      "<font color=\"red\">Error: Element index must be a whole number from 0 to 65535 "
      "or left blank.</font>");
    return false;
  }
  return true;
}

void SmartRadarService::update_parameter_batch_buttons()
{
  const bool write = param_action_combo->currentIndex() == 0;
  const bool empty = parameter_batch.params.empty();
  add_parameter_batch_button->setText(write ? "Add Write to Batch" : "Add Read to Batch");
  const bool send_write = empty ? write : parameter_batch_is_write;
  send_parameter_batch_button->setText(send_write ? "Send Write Batch" : "Send Read Batch");
  send_parameter_batch_button->setEnabled(!empty && write == parameter_batch_is_write);
}

void SmartRadarService::add_parameter_to_batch()
{
  uint32_t sensor_id;
  uint16_t index;
  bool has_index;
  if (!read_parameter_target(sensor_id) || !read_element_index(has_index, index)) {
    return;
  }
  const QString section = param_section_name->text();
  const QString name = param_name_line_edit->text();
  const bool write = param_action_combo->currentIndex() == 0;
  const QString value = write ? param_value_line_edit->text() : QString();
  if (section.trimmed().isEmpty() || name.trimmed().isEmpty()) {
    response_text_edit->append(
      "<font color=\"red\">Error: Section and parameter name are required for a batch row.</font>");
    return;
  }
  if (write && value.trimmed().isEmpty()) {
    response_text_edit->append("<font color=\"red\">Error: Value must be provided for write!</font>");
    return;
  }
  const int row = parameter_batch_table->rowCount();
  if (row == 0) {
    parameter_batch_is_write = write;
    parameter_batch.sensor_id = sensor_id;
    parameter_batch.section_name = section.toStdString();
  } else if (parameter_batch_is_write != write) {
    response_text_edit->append(
      "<font color=\"red\">Error: Reads and writes cannot share a batch. "
      "Switch back to the queued action or remove its rows first.</font>");
    return;
  } else if (
    parameter_batch.sensor_id != sensor_id || parameter_batch.section_name != section.toStdString())
  {
    response_text_edit->append(
      "<font color=\"red\">Error: All batch rows must use the same sensor ID and section.</font>");
    return;
  }
  parameter_batch.params.push_back(name.toStdString());
  parameter_batch.values.push_back(value.toStdString());
  parameter_batch.value_types.push_back(param_value_type->currentIndex());
  // Keep indices aligned while editing; omit them on send if every index cell is blank.
  parameter_batch.dim_indices.push_back(has_index ? index : 0);
  const QStringList columns{QString::number(sensor_id), section, name,
    param_value_type->currentText(), value, has_index ? QString::number(index) : QString()};
  parameter_batch_table->insertRow(row);
  for (int column = 0; column < columns.size(); ++column) {
    parameter_batch_table->setItem(row, column, new QTableWidgetItem(columns[column]));
  }
  parameter_batch_table->selectRow(row);
  update_parameter_batch_buttons();
}

void SmartRadarService::remove_parameter_from_batch()
{
  const auto selection = parameter_batch_table->selectedItems();
  if (selection.isEmpty()) {
    return;
  }
  const int row = selection.front()->row();
  parameter_batch.params.erase(parameter_batch.params.begin() + row);
  parameter_batch.values.erase(parameter_batch.values.begin() + row);
  parameter_batch.value_types.erase(parameter_batch.value_types.begin() + row);
  parameter_batch.dim_indices.erase(parameter_batch.dim_indices.begin() + row);
  parameter_batch_table->removeRow(row);
  update_parameter_batch_buttons();
}

void SmartRadarService::send_parameter_batch()
{
  if (parameter_batch.params.empty()) {
    return;
  }
  bool has_index = false;
  for (int row = 0; row < parameter_batch_table->rowCount(); ++row) {
    if (!parameter_batch_table->item(row, 5)->text().isEmpty()) {
      has_index = true;
      break;
    }
  }
  const auto & batch = parameter_batch;
  const QString submission = QString("Submitting %1 parameter %2 (sensor %3, section %4)")
    .arg(parameter_batch_table->rowCount())
    .arg(parameter_batch_is_write ? "writes" : "reads")
    .arg(batch.sensor_id).arg(QString::fromStdString(batch.section_name));
  if (parameter_batch_is_write) {
    auto request = std::make_shared<umrr_ros2_msgs::srv::SetMode::Request>(batch);
    if (!has_index) {
      request->dim_indices.clear();
    }
    submit_parameter_write(request, submission);
  } else {
    auto request = std::make_shared<umrr_ros2_msgs::srv::GetMode::Request>();
    request->sensor_id = batch.sensor_id;
    request->section_name = batch.section_name;
    request->params = batch.params;
    request->param_types = batch.value_types;
    if (has_index) {
      request->dim_indices = batch.dim_indices;
    }
    submit_parameter_read(request, submission);
  }
}

void SmartRadarService::submit_parameter_write(
  const umrr_ros2_msgs::srv::SetMode::Request::SharedPtr & request,
  const QString & submission)
{
  if (!mode_client->wait_for_service(SERVICE_AVAILABILITY_TIMEOUT)) {
    response_text_edit->append("<font color=\"red\">SetMode service not available!</font>");
    return;
  }
  response_text_edit->append(submission.toHtmlEscaped());
  auto result = mode_client->async_send_request(request);
  switch (rclcpp::spin_until_future_complete(client_node, result)) {
    case rclcpp::FutureReturnCode::SUCCESS:
      response_text_edit->append(
        "Service reply (submission only, not sensor readback): " +
        QString::fromStdString(result.get()->res).toHtmlEscaped());
      break;
    case rclcpp::FutureReturnCode::TIMEOUT:
      response_text_edit->append("<font color=\"red\">Service timed out!</font>");
      break;
    case rclcpp::FutureReturnCode::INTERRUPTED:
      response_text_edit->append("<font color=\"red\">Service call was interrupted!</font>");
      break;
    default:
      response_text_edit->append("<font color=\"red\">Service call failed due to unknown reason!</font>");
      break;
  }
}

void SmartRadarService::submit_parameter_read(
  const umrr_ros2_msgs::srv::GetMode::Request::SharedPtr & request,
  const QString & submission)
{
  if (!get_param_client->wait_for_service(SERVICE_AVAILABILITY_TIMEOUT)) {
    response_text_edit->append("<font color=\"red\">GetMode service not available!</font>");
    return;
  }
  response_text_edit->append(submission.toHtmlEscaped());
  auto result = get_param_client->async_send_request(request);
  switch (rclcpp::spin_until_future_complete(client_node, result)) {
    case rclcpp::FutureReturnCode::SUCCESS:
      response_text_edit->append(
        "Service reply (submission only, not sensor readback): " +
        QString::fromStdString(result.get()->res).toHtmlEscaped());
      break;
    case rclcpp::FutureReturnCode::TIMEOUT:
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Service timed out!");
      response_text_edit->append("<font color=\"red\">Service timed out!</font>");
      break;
    case rclcpp::FutureReturnCode::INTERRUPTED:
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Service call was interrupted!");
      response_text_edit->append("<font color=\"red\">Service call was interrupted!</font>");
      break;
    default:
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Service call failed due to unknown reason!");
      response_text_edit->append("<font color=\"red\">Service call failed due to unknown reason!</font>");
      break;
  }
}

void SmartRadarService::on_send_param()
{
  uint32_t sensor_id;
  uint16_t element_index;
  bool has_index;
  if (!read_parameter_target(sensor_id) || !read_element_index(has_index, element_index)) {
    return;
  }
  if (param_name_line_edit->text().isEmpty()) {
    response_text_edit->append("<font color=\"red\">Error: Parameter name must be filled!</font>");
    return;
  }

  const bool write = param_action_combo->currentIndex() == 0;
  const QString submission = QString("Submitting parameter %1 (sensor %2, section %3, "
    "parameter %4, requested element index: %5)")
    .arg(write ? "write" : "read", param_sensor_id->text(), param_section_name->text(),
      param_name_line_edit->text(),
      has_index ? QString::number(element_index) : QString("default (omitted)"));

  if (write) {
    // Writing param 
    if (param_value_line_edit->text().isEmpty()) {
      response_text_edit->append("<font color=\"red\">Error: Value must be provided for write!</font>");
      return;
    }
    auto request = std::make_shared<umrr_ros2_msgs::srv::SetMode::Request>();
    request->section_name = param_section_name->text().toStdString();
    request->params.push_back(param_name_line_edit->text().toStdString());
    request->sensor_id = sensor_id;
    request->value_types.push_back(param_value_type->currentIndex());
    request->values.push_back(param_value_line_edit->text().toStdString());
    if (has_index) {
      request->dim_indices.push_back(element_index);
    }
    submit_parameter_write(request, submission);
  }
  else {
    // Reading param
    auto request = std::make_shared<umrr_ros2_msgs::srv::GetMode::Request>();
    request->section_name = param_section_name->text().toStdString();
    request->params.push_back(param_name_line_edit->text().toStdString());
    request->sensor_id = sensor_id;
    request->param_types.push_back(param_value_type->currentIndex());
    if (has_index) {
      request->dim_indices.push_back(element_index);
    }
    submit_parameter_read(request, submission);
  }
}

void SmartRadarService::on_send_command()
{
  // Validate inputs
  if (command_name_line_edit->text().isEmpty() || command_value_line_edit->text().isEmpty() || command_sensor_id->text().isEmpty()) {
    response_text_edit->append("<font color=\"red\">Error: All command fields must be filled. Add dummy value of command if not specified!</font>");
    return;
  }

  if (!command_client) {
    RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Failed to create command client");
    return;
  }

  if(!command_client->wait_for_service(SERVICE_AVAILABILITY_TIMEOUT)) {
    RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Service not available!");
    response_text_edit->append("<font color=\"red\">Service not available! Is the radar node running?</font>");
    return;
  }

  auto request = std::make_shared<umrr_ros2_msgs::srv::SendCommand::Request>();
  request->section_name = command_section_name->text().toStdString();
  request->command = command_name_line_edit->text().toStdString();
  request->value = std::stoi(command_value_line_edit->text().toUtf8().constData());
  request->sensor_id = std::stoi(command_sensor_id->text().toUtf8().constData());

  auto result = command_client->async_send_request(request);
  auto status = rclcpp::spin_until_future_complete(client_node, result); 

  switch (status) {
    case rclcpp::FutureReturnCode::SUCCESS:
      {
        auto response = result.get();
        QString response_msg = QString::fromStdString(response->res);
        response_text_edit->append(response_msg);
      }
      break;

    case rclcpp::FutureReturnCode::TIMEOUT:
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Service timed out!");
      response_text_edit->append("<font color=\"red\">Service timed out!</font>");
      break;
      
    case rclcpp::FutureReturnCode::INTERRUPTED:
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Service call was interrupted!");
      response_text_edit->append("<font color=\"red\">Service call was interrupted!</font>");
      break;
      
    default:
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Service call failed due to unknown reason!");
      response_text_edit->append("<font color=\"red\">Service call failed due to unknown reason!</font>");
      break;
  }
}

bool SmartRadarService::read_status_form(StatusRead & read)
{
  read.section = status_section_name->text();
  read.name = status_name_line_edit->text();
  if (read.section.trimmed().isEmpty() || read.name.trimmed().isEmpty()) {
    response_text_edit->append(
      "<font color=\"red\">Error: Status name and section must be filled.</font>");
    return false;
  }

  const QString id_text = status_sensor_id->text().trimmed();
  static const QRegularExpression decimal(QStringLiteral("\\A[0-9]+\\z"));
  bool ok = false;
  read.sensor_id = id_text.toUInt(&ok, 10);
  if (!ok || !decimal.match(id_text).hasMatch()) {
    response_text_edit->append(
      "<font color=\"red\">Error: Sensor ID must be a whole number from 0 to 4294967295.</font>");
    return false;
  }

  const auto selected = status_table_widget->selectedItems();
  if (!selected.isEmpty()) {
    const int row = selected.front()->row();
    const QString metadata_type = status_table_widget->item(row, 3)->text().trimmed().toLower();
    if (read.section == status_table_widget->item(row, 0)->text() &&
      read.name == status_table_widget->item(row, 1)->text() &&
      status_value_type->findData(metadata_type) < 0)
    {
      response_text_edit->append("<font color=\"red\">Error: Unsupported Status metadata type.</font>");
      return false;
    }
  }

  const int type = status_value_type->currentIndex();
  if (type < 0 || type > 3) {
    response_text_edit->append("<font color=\"red\">Error: Choose a supported Status type.</font>");
    return false;
  }
  read.type = static_cast<uint8_t>(type);
  return true;
}

void SmartRadarService::on_get_status()
{
  StatusRead read{};
  if (read_status_form(read)) {
    submit_status_reads({read});
  }
}

void SmartRadarService::add_status_to_batch()
{
  StatusRead read{};
  if (!read_status_form(read)) {
    return;
  }
  if (!status_batch.empty() &&
    (read.sensor_id != status_batch.front().sensor_id || read.section != status_batch.front().section))
  {
    response_text_edit->append(
      "<font color=\"red\">Error: All Status batch rows must use the same sensor ID and exact section.</font>");
    return;
  }

  status_batch.push_back(read);
  const int row = status_batch_table->rowCount();
  status_batch_table->insertRow(row);
  status_batch_table->setItem(row, 0, new QTableWidgetItem(QString::number(read.sensor_id)));
  status_batch_table->setItem(row, 1, new QTableWidgetItem(read.section));
  status_batch_table->setItem(row, 2, new QTableWidgetItem(read.name));
  status_batch_table->setItem(row, 3, new QTableWidgetItem(status_value_type->itemText(read.type)));
  update_status_batch_buttons();
}

void SmartRadarService::remove_status_from_batch()
{
  const auto selected = status_batch_table->selectedItems();
  if (selected.isEmpty()) {
    return;
  }
  const int row = selected.front()->row();
  status_batch.erase(status_batch.begin() + row);
  status_batch_table->removeRow(row);
  update_status_batch_buttons();
}

void SmartRadarService::update_status_batch_buttons()
{
  remove_status_batch_button->setEnabled(!status_batch_table->selectedItems().isEmpty());
  send_status_batch_button->setEnabled(!status_batch.empty());
}

void SmartRadarService::send_status_batch()
{
  submit_status_reads(status_batch);
}

void SmartRadarService::submit_status_reads(const std::vector<StatusRead> & reads)
{
  if (reads.empty()) {
    return;
  }
  if (!status_client || !status_client->wait_for_service(SERVICE_AVAILABILITY_TIMEOUT)) {
    response_text_edit->append("<font color=\"red\">GetStatus service not available!</font>");
    return;
  }

  auto request = std::make_shared<umrr_ros2_msgs::srv::GetStatus::Request>();
  request->section_name = reads.front().section.toStdString();
  request->sensor_id = reads.front().sensor_id;
  for (const auto & read : reads) {
    request->statuses.push_back(read.name.toStdString());
    request->status_types.push_back(read.type);
  }

  const QString submission = QString("Submitting %1 Status read(s) (sensor %2, section %3)")
    .arg(reads.size()).arg(request->sensor_id).arg(reads.front().section);
  response_text_edit->append(submission.toHtmlEscaped());
  auto result = status_client->async_send_request(request);
  switch (rclcpp::spin_until_future_complete(client_node, result)) {
    case rclcpp::FutureReturnCode::SUCCESS:
      response_text_edit->append(
        "Service reply (submission only, not sensor readback): " +
        QString::fromStdString(result.get()->res).toHtmlEscaped());
      break;

    case rclcpp::FutureReturnCode::TIMEOUT:
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Service timed out!");
      response_text_edit->append("<font color=\"red\">Service timed out!</font>");
      break;
      
    case rclcpp::FutureReturnCode::INTERRUPTED:
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Service call was interrupted!");
      response_text_edit->append("<font color=\"red\">Service call was interrupted!</font>");
      break;
      
    default:
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Service call failed due to unknown reason!");
      response_text_edit->append("<font color=\"red\">Service call failed due to unknown reason!</font>");
      break;
  }
}

}  // namespace smart_rviz_plugin

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(smart_rviz_plugin::SmartRadarService, rviz_common::Panel)
