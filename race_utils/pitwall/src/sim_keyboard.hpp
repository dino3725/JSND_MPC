#pragma once

#include <QApplication>
#include <QKeyEvent>
#include <QPushButton>
#include <QSet>
#include <QTimer>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>

namespace pitwall
{
// Only the isolated Gym launcher constructs this object. Keep keyboard handling
// inside RViz and release the controls on focus loss.
class SimKeyboard final : public QObject
{
public:
  SimKeyboard(QPushButton * button, rclcpp::Node::SharedPtr node)
  : QObject(button), button_(button),
    pub_(node->create_publisher<sensor_msgs::msg::Joy>("/jsnd_test0/keyboard", 2))
  {
    qApp->installEventFilter(this);
    connect(button_, &QPushButton::toggled, this, [this](bool) {reset();});
    auto * timer = new QTimer(this);
    connect(timer, &QTimer::timeout, this, [this]() {publish();});
    timer->start(20);
  }

private:
  void reset()
  {
    held_.clear();
    automatic_ = false;
    neutral_ = 0;
  }

  bool eventFilter(QObject *, QEvent * event) override
  {
    if (!button_->isChecked()) {return false;}
    if (event->type() == QEvent::ApplicationDeactivate) {reset();}
    if (event->type() != QEvent::KeyPress && event->type() != QEvent::KeyRelease) {
      return false;
    }
    if (QApplication::activeWindow() != button_->window()) {return false;}
    auto * key = static_cast<QKeyEvent *>(event);
    const int code = key->key();
    if (key->modifiers() & (Qt::ControlModifier | Qt::AltModifier | Qt::MetaModifier) &&
      event->type() == QEvent::KeyPress) {return false;}
    switch (code) {
      case Qt::Key_A:
      case Qt::Key_H:
      case Qt::Key_Space:
        if (!key->isAutoRepeat() && event->type() == QEvent::KeyPress) {
          reset();
          automatic_ = code == Qt::Key_A;
          neutral_ = automatic_ ? 4 : 0;  // release manual before the engage edge
        }
        return true;
      case Qt::Key_Left:
      case Qt::Key_Right:
      case Qt::Key_Up:
      case Qt::Key_Down:
        if (!key->isAutoRepeat()) {
          if (event->type() == QEvent::KeyPress) {held_.insert(code);} else {held_.remove(code);}
        }
        return true;
      default:
        return false;
    }
  }

  void publish()
  {
    if (!button_->isChecked()) {return;}
    if (QApplication::activeWindow() != button_->window()) {reset();}
    sensor_msgs::msg::Joy joy;
    joy.axes = {0.f, 0.8f * (held_.contains(Qt::Key_Up) - held_.contains(Qt::Key_Down)),
      0.f, float(held_.contains(Qt::Key_Left) - held_.contains(Qt::Key_Right))};
    joy.buttons.resize(8);
    if (neutral_ > 0) {--neutral_;} else {joy.buttons[automatic_ ? 5 : 4] = 1;}
    pub_->publish(joy);
  }

  QPushButton * button_;
  rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr pub_;
  QSet<int> held_;
  bool automatic_ = false;
  int neutral_ = 0;
};
}  // namespace pitwall
