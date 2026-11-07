#!/usr/bin/env python3
"""Start the stock rqt_image_view plugin, then place/size its window (WSLg has no window tools like xdotool, and
rqt otherwise reopens as a tiny window). Usage: rqt_view.py <topic> [x y w h]   (default 20 40 740 480)"""
import sys
from python_qt_binding.QtCore import QTimer
from python_qt_binding.QtWidgets import QApplication, QMainWindow
from rqt_gui.main import Main

args = sys.argv[:]
geo = (20, 40, 740, 480)
if len(args) >= 6:
    geo = tuple(int(v) for v in args[-4:]); args = args[:-4]


def place():
    for w in QApplication.topLevelWidgets():
        if isinstance(w, QMainWindow):
            w.setGeometry(*geo)


_orig = QApplication.__init__


def _init(self, *a, **k):
    _orig(self, *a, **k)
    for ms in range(1000, 16000, 1000):   # retry for 15 s: the window appears (and rqt restores its saved geometry) at a variable time
        QTimer.singleShot(ms, place)


QApplication.__init__ = _init


def add_arguments(parser):
    group = parser.add_argument_group('Options for rqt_image_view plugin')
    group.add_argument('topic', nargs='?', help='The topic name to subscribe to')


sys.exit(Main().main(args, standalone='rqt_image_view/ImageView', plugin_argument_provider=add_arguments))
