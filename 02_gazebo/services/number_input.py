"""원격 화면에서 수치 입력과 한 단계씩 조정을 함께 지원한다."""
from PyQt5.QtWidgets import QHBoxLayout, QPushButton, QSpinBox, QWidget


def with_step_buttons(field):
    field.setToolTip(f"{field.minimum()} ~ {field.maximum()}")
    field.setButtonSymbols(QSpinBox.NoButtons)
    editor = QWidget()
    controls = QHBoxLayout(editor)
    controls.setContentsMargins(0, 0, 0, 0)
    controls.setSpacing(2)
    for symbol, change in (("−", field.stepDown), ("+", field.stepUp)):
        button = QPushButton(symbol, objectName="step")
        button.setFixedSize(24, 34)
        button.clicked.connect(change)
        button.clicked.connect(field.lineEdit().deselect)
        controls.addWidget(button)
    controls.insertWidget(1, field)
    return editor
