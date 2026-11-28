#pragma once

#include <QQuickWindow>
#include <gz/gui/Plugin.hh>
#include <gz/transport/Node.hh>

namespace fpv_keyboard_control
{
class GazeboKeyboard : public gz::gui::Plugin
{
    Q_OBJECT
public:
    void LoadConfig(const tinyxml2::XMLElement *) override;

private:
    bool eventFilter(QObject *object, QEvent *event) override;
    void publish_keys();
    QQuickWindow *window_{};
    int held_keys_{};
    gz::transport::Node transport_;
    gz::transport::Node::Publisher keys_pub_;
};
}
