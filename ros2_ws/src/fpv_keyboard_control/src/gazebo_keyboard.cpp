#include "fpv_keyboard_control/gazebo_keyboard.h"
#include "fpv_keyboard_control/flight_keys.h"

#include <QKeyEvent>
#include <QTimer>
#include <gz/gui/Application.hh>
#include <gz/gui/MainWindow.hh>
#include <gz/plugin/Register.hh>
#include <gz/msgs/int32.pb.h>

namespace fpv_keyboard_control
{
namespace
{
int flight_key(int key)
{
    switch (key)
    {
        case Qt::Key_Space:
            return arm;
        case Qt::Key_M:
            return mode;
        case Qt::Key_H:
            return hover;
        case Qt::Key_W:
            return climb;
        case Qt::Key_S:
            return descend;
        case Qt::Key_Right:
            return roll_right;
        case Qt::Key_Left:
            return roll_left;
        case Qt::Key_Up:
            return pitch_forward;
        case Qt::Key_Down:
            return pitch_back;
        case Qt::Key_D:
            return yaw_right;
        case Qt::Key_A:
            return yaw_left;
        default:
            return 0;
    }
}
}

void GazeboKeyboard::LoadConfig(const tinyxml2::XMLElement *)
{
    auto *main = gz::gui::App()->findChild<gz::gui::MainWindow *>();
    window_ = main->QuickWindow();
    window_->installEventFilter(this);
    keys_pub_ = transport_.Advertise<gz::msgs::Int32>("/flight_bench/keys");
    auto *timer = new QTimer(this);
    connect(timer, &QTimer::timeout, this, &GazeboKeyboard::publish_keys);
    timer->start(100);
}

void GazeboKeyboard::publish_keys()
{
    gz::msgs::Int32 msg;
    msg.set_data(held_keys_);
    keys_pub_.Publish(msg);
}

bool GazeboKeyboard::eventFilter(QObject *object, QEvent *event)
{
    if (object == window_)
    {
        if (event->type() == QEvent::WindowDeactivate || event->type() == QEvent::FocusOut)
        {
            held_keys_ = 0;
            publish_keys();
        }
        if (event->type() == QEvent::KeyPress || event->type() == QEvent::KeyRelease ||
                event->type() == QEvent::ShortcutOverride)
        {
            auto *input = static_cast<QKeyEvent *>(event);
            const int bit = flight_key(input->key());
            const bool releasing = event->type() == QEvent::KeyRelease && (held_keys_ & bit);
            const bool shortcut = input->modifiers() & (Qt::ControlModifier | Qt::AltModifier | Qt::MetaModifier);
            if (bit && (releasing || !shortcut))
            {
                if (!input->isAutoRepeat() && event->type() != QEvent::ShortcutOverride)
                {
                    if (event->type() == QEvent::KeyPress)
                    {
                        held_keys_ |= bit;
                    }
                    else
                    {
                        held_keys_ &= ~bit;
                    }
                    publish_keys();
                }
                event->accept();
                return true;
            }
        }
    }
    return QObject::eventFilter(object, event);
}

}

GZ_ADD_PLUGIN(fpv_keyboard_control::GazeboKeyboard, gz::gui::Plugin)
