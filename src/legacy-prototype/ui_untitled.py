# -*- coding: utf-8 -*-

################################################################################
## Form generated from reading UI file 'untitled.ui'
##
## Created by: Qt User Interface Compiler version 6.12.0
##
## WARNING! All changes made in this file will be lost when recompiling UI file!
################################################################################

from PySide6.QtCore import (QCoreApplication, QDate, QDateTime, QLocale,
    QMetaObject, QObject, QPoint, QRect,
    QSize, QTime, QUrl, Qt)
from PySide6.QtGui import (QBrush, QColor, QConicalGradient, QCursor,
    QFont, QFontDatabase, QGradient, QIcon,
    QImage, QKeySequence, QLinearGradient, QPainter,
    QPalette, QPixmap, QRadialGradient, QTransform)
from PySide6.QtWidgets import (QAbstractItemView, QApplication, QCheckBox, QDoubleSpinBox,
    QGridLayout, QGroupBox, QHBoxLayout, QLabel,
    QListWidget, QListWidgetItem, QMainWindow, QPushButton,
    QSizePolicy, QSlider, QSpacerItem, QStatusBar,
    QVBoxLayout, QWidget)

class Ui_MainWindow(object):
    def setupUi(self, MainWindow):
        if not MainWindow.objectName():
            MainWindow.setObjectName(u"MainWindow")
        MainWindow.resize(980, 620)
        self.centralwidget = QWidget(MainWindow)
        self.centralwidget.setObjectName(u"centralwidget")
        self.verticalLayout = QVBoxLayout(self.centralwidget)
        self.verticalLayout.setObjectName(u"verticalLayout")
        self.headerLayout = QHBoxLayout()
        self.headerLayout.setObjectName(u"headerLayout")
        self.label_title = QLabel(self.centralwidget)
        self.label_title.setObjectName(u"label_title")
        font = QFont()
        font.setPointSize(13)
        font.setBold(True)
        self.label_title.setFont(font)

        self.headerLayout.addWidget(self.label_title)

        self.headerSpacer = QSpacerItem(40, 20, QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Minimum)

        self.headerLayout.addItem(self.headerSpacer)

        self.label_status = QLabel(self.centralwidget)
        self.label_status.setObjectName(u"label_status")
        self.label_status.setMinimumSize(QSize(128, 30))
        self.label_status.setAlignment(Qt.AlignmentFlag.AlignCenter)

        self.headerLayout.addWidget(self.label_status)

        self.btn_enable = QPushButton(self.centralwidget)
        self.btn_enable.setObjectName(u"btn_enable")
        self.btn_enable.setMinimumSize(QSize(150, 52))
        font1 = QFont()
        font1.setPointSize(11)
        font1.setBold(True)
        self.btn_enable.setFont(font1)
        self.btn_enable.setCheckable(True)

        self.headerLayout.addWidget(self.btn_enable)


        self.verticalLayout.addLayout(self.headerLayout)

        self.group_joints = QGroupBox(self.centralwidget)
        self.group_joints.setObjectName(u"group_joints")
        self.grid_joints = QGridLayout(self.group_joints)
        self.grid_joints.setObjectName(u"grid_joints")
        self.label_axis1 = QLabel(self.group_joints)
        self.label_axis1.setObjectName(u"label_axis1")
        self.label_axis1.setMinimumSize(QSize(110, 0))

        self.grid_joints.addWidget(self.label_axis1, 0, 0, 1, 1)

        self.spin_j1 = QDoubleSpinBox(self.group_joints)
        self.spin_j1.setObjectName(u"spin_j1")
        self.spin_j1.setMinimumSize(QSize(96, 0))
        self.spin_j1.setDecimals(2)
        self.spin_j1.setMaximum(180.000000000000000)
        self.spin_j1.setMinimum(-180.000000000000000)
        self.spin_j1.setSingleStep(0.500000000000000)

        self.grid_joints.addWidget(self.spin_j1, 0, 1, 1, 1)

        self.slider_j1 = QSlider(self.group_joints)
        self.slider_j1.setObjectName(u"slider_j1")
        self.slider_j1.setMinimumSize(QSize(0, 26))
        self.slider_j1.setOrientation(Qt.Orientation.Horizontal)

        self.grid_joints.addWidget(self.slider_j1, 0, 2, 1, 1)

        self.label_axis2 = QLabel(self.group_joints)
        self.label_axis2.setObjectName(u"label_axis2")

        self.grid_joints.addWidget(self.label_axis2, 1, 0, 1, 1)

        self.spin_j2 = QDoubleSpinBox(self.group_joints)
        self.spin_j2.setObjectName(u"spin_j2")
        self.spin_j2.setDecimals(2)
        self.spin_j2.setMaximum(180.000000000000000)
        self.spin_j2.setMinimum(-180.000000000000000)
        self.spin_j2.setSingleStep(0.500000000000000)

        self.grid_joints.addWidget(self.spin_j2, 1, 1, 1, 1)

        self.slider_j2 = QSlider(self.group_joints)
        self.slider_j2.setObjectName(u"slider_j2")
        self.slider_j2.setMinimumSize(QSize(0, 26))
        self.slider_j2.setOrientation(Qt.Orientation.Horizontal)

        self.grid_joints.addWidget(self.slider_j2, 1, 2, 1, 1)

        self.label_axis3 = QLabel(self.group_joints)
        self.label_axis3.setObjectName(u"label_axis3")

        self.grid_joints.addWidget(self.label_axis3, 2, 0, 1, 1)

        self.spin_j3 = QDoubleSpinBox(self.group_joints)
        self.spin_j3.setObjectName(u"spin_j3")
        self.spin_j3.setDecimals(2)
        self.spin_j3.setMaximum(180.000000000000000)
        self.spin_j3.setMinimum(-180.000000000000000)
        self.spin_j3.setSingleStep(0.500000000000000)

        self.grid_joints.addWidget(self.spin_j3, 2, 1, 1, 1)

        self.slider_j3 = QSlider(self.group_joints)
        self.slider_j3.setObjectName(u"slider_j3")
        self.slider_j3.setMinimumSize(QSize(0, 26))
        self.slider_j3.setOrientation(Qt.Orientation.Horizontal)

        self.grid_joints.addWidget(self.slider_j3, 2, 2, 1, 1)

        self.label_axis4 = QLabel(self.group_joints)
        self.label_axis4.setObjectName(u"label_axis4")

        self.grid_joints.addWidget(self.label_axis4, 3, 0, 1, 1)

        self.spin_j4 = QDoubleSpinBox(self.group_joints)
        self.spin_j4.setObjectName(u"spin_j4")
        self.spin_j4.setDecimals(2)
        self.spin_j4.setMaximum(180.000000000000000)
        self.spin_j4.setMinimum(-180.000000000000000)
        self.spin_j4.setSingleStep(0.500000000000000)

        self.grid_joints.addWidget(self.spin_j4, 3, 1, 1, 1)

        self.slider_j4 = QSlider(self.group_joints)
        self.slider_j4.setObjectName(u"slider_j4")
        self.slider_j4.setMinimumSize(QSize(0, 26))
        self.slider_j4.setOrientation(Qt.Orientation.Horizontal)

        self.grid_joints.addWidget(self.slider_j4, 3, 2, 1, 1)

        self.label_axis5 = QLabel(self.group_joints)
        self.label_axis5.setObjectName(u"label_axis5")

        self.grid_joints.addWidget(self.label_axis5, 4, 0, 1, 1)

        self.spin_j5 = QDoubleSpinBox(self.group_joints)
        self.spin_j5.setObjectName(u"spin_j5")
        self.spin_j5.setDecimals(2)
        self.spin_j5.setMaximum(180.000000000000000)
        self.spin_j5.setMinimum(-180.000000000000000)
        self.spin_j5.setSingleStep(0.500000000000000)

        self.grid_joints.addWidget(self.spin_j5, 4, 1, 1, 1)

        self.slider_j5 = QSlider(self.group_joints)
        self.slider_j5.setObjectName(u"slider_j5")
        self.slider_j5.setMinimumSize(QSize(0, 26))
        self.slider_j5.setOrientation(Qt.Orientation.Horizontal)

        self.grid_joints.addWidget(self.slider_j5, 4, 2, 1, 1)

        self.label_axis6 = QLabel(self.group_joints)
        self.label_axis6.setObjectName(u"label_axis6")

        self.grid_joints.addWidget(self.label_axis6, 5, 0, 1, 1)

        self.spin_j6 = QDoubleSpinBox(self.group_joints)
        self.spin_j6.setObjectName(u"spin_j6")
        self.spin_j6.setDecimals(2)
        self.spin_j6.setMaximum(180.000000000000000)
        self.spin_j6.setMinimum(-180.000000000000000)
        self.spin_j6.setSingleStep(0.500000000000000)

        self.grid_joints.addWidget(self.spin_j6, 5, 1, 1, 1)

        self.slider_j6 = QSlider(self.group_joints)
        self.slider_j6.setObjectName(u"slider_j6")
        self.slider_j6.setMinimumSize(QSize(0, 26))
        self.slider_j6.setOrientation(Qt.Orientation.Horizontal)

        self.grid_joints.addWidget(self.slider_j6, 5, 2, 1, 1)


        self.verticalLayout.addWidget(self.group_joints)

        self.group_ports = QGroupBox(self.centralwidget)
        self.group_ports.setObjectName(u"group_ports")
        self.portsLayout = QHBoxLayout(self.group_ports)
        self.portsLayout.setObjectName(u"portsLayout")
        self.list_ports = QListWidget(self.group_ports)
        self.list_ports.setObjectName(u"list_ports")
        self.list_ports.setMinimumSize(QSize(0, 150))
        self.list_ports.setSelectionMode(QAbstractItemView.SelectionMode.ExtendedSelection)

        self.portsLayout.addWidget(self.list_ports)

        self.portButtonsLayout = QVBoxLayout()
        self.portButtonsLayout.setObjectName(u"portButtonsLayout")
        self.btn_refresh = QPushButton(self.group_ports)
        self.btn_refresh.setObjectName(u"btn_refresh")

        self.portButtonsLayout.addWidget(self.btn_refresh)

        self.btn_confirm_port = QPushButton(self.group_ports)
        self.btn_confirm_port.setObjectName(u"btn_confirm_port")

        self.portButtonsLayout.addWidget(self.btn_confirm_port)

        self.btn_zero = QPushButton(self.group_ports)
        self.btn_zero.setObjectName(u"btn_zero")

        self.portButtonsLayout.addWidget(self.btn_zero)

        self.chk_sim = QCheckBox(self.group_ports)
        self.chk_sim.setObjectName(u"chk_sim")
        self.chk_sim.setChecked(False)

        self.portButtonsLayout.addWidget(self.chk_sim)

        self.portSpacer = QSpacerItem(20, 10, QSizePolicy.Policy.Minimum, QSizePolicy.Policy.Expanding)

        self.portButtonsLayout.addItem(self.portSpacer)


        self.portsLayout.addLayout(self.portButtonsLayout)


        self.verticalLayout.addWidget(self.group_ports)

        MainWindow.setCentralWidget(self.centralwidget)
        self.statusbar = QStatusBar(MainWindow)
        self.statusbar.setObjectName(u"statusbar")
        MainWindow.setStatusBar(self.statusbar)

        self.retranslateUi(MainWindow)

        QMetaObject.connectSlotsByName(MainWindow)
    # setupUi

    def retranslateUi(self, MainWindow):
        MainWindow.setWindowTitle(QCoreApplication.translate("MainWindow", u"reBot B601-RS \u5173\u8282\u63a7\u5236", None))
        self.label_title.setText(QCoreApplication.translate("MainWindow", u"reBot B601-RS \u5173\u8282\u89d2\u5ea6\u63a7\u5236", None))
        self.label_status.setText(QCoreApplication.translate("MainWindow", u"\u672a\u8fde\u63a5", None))
        self.btn_enable.setText(QCoreApplication.translate("MainWindow", u"\u4e0a\u4f7f\u80fd", None))
        self.group_joints.setTitle(QCoreApplication.translate("MainWindow", u"\u5173\u8282\u63a7\u5236\uff08\u5355\u4f4d\uff1a\u5ea6\uff09", None))
        self.label_axis1.setText(QCoreApplication.translate("MainWindow", u"\u8f741 (J1)", None))
        self.spin_j1.setSuffix(QCoreApplication.translate("MainWindow", u" \u00b0", None))
        self.label_axis2.setText(QCoreApplication.translate("MainWindow", u"\u8f742 (J2)", None))
        self.spin_j2.setSuffix(QCoreApplication.translate("MainWindow", u" \u00b0", None))
        self.label_axis3.setText(QCoreApplication.translate("MainWindow", u"\u8f743 (J3)", None))
        self.spin_j3.setSuffix(QCoreApplication.translate("MainWindow", u" \u00b0", None))
        self.label_axis4.setText(QCoreApplication.translate("MainWindow", u"\u8f744 (J4)", None))
        self.spin_j4.setSuffix(QCoreApplication.translate("MainWindow", u" \u00b0", None))
        self.label_axis5.setText(QCoreApplication.translate("MainWindow", u"\u8f745 (J5)", None))
        self.spin_j5.setSuffix(QCoreApplication.translate("MainWindow", u" \u00b0", None))
        self.label_axis6.setText(QCoreApplication.translate("MainWindow", u"\u8f746 (J6)", None))
        self.spin_j6.setSuffix(QCoreApplication.translate("MainWindow", u" \u00b0", None))
        self.group_ports.setTitle(QCoreApplication.translate("MainWindow", u"\u63a5\u53e3\u9009\u62e9\uff08\u53ef\u591a\u9009\uff09", None))
        self.btn_refresh.setText(QCoreApplication.translate("MainWindow", u"\u5237\u65b0\u63a5\u53e3", None))
        self.btn_confirm_port.setText(QCoreApplication.translate("MainWindow", u"\u786e\u8ba4\u63a5\u53e3", None))
        self.btn_zero.setText(QCoreApplication.translate("MainWindow", u"\u6821\u51c6\u96f6\u70b9", None))
        self.chk_sim.setText(QCoreApplication.translate("MainWindow", u"\u6a21\u62df\u6a21\u5f0f\uff08\u65e0\u786c\u4ef6\uff09", None))
    # retranslateUi

