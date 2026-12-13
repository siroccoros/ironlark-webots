// Ironlark Webots: header-only project relocation stub.
#ifndef WB_PROJECT_RELOCATION_DIALOG_HPP
#define WB_PROJECT_RELOCATION_DIALOG_HPP

#include <QtCore/QString>
class QWidget;

class WbProjectRelocationDialog {
public:
  static bool validateLocation(QWidget *, QString &, bool = false) { return true; }
};

#endif
