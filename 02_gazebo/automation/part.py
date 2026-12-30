"""작업대와 동일한 부품 형상을 사용하며 질량과 접촉면의 마찰계수만 바꾼다."""
from xml.etree import ElementTree

from automation.assessment import ObservationError


def part_description(name, settings, world_path="/tmp/workcell.sdf"):
    """시뮬레이터가 로드한 부품에서 시각·충돌 형상을 그대로 가져온다."""
    world = ElementTree.parse(world_path)
    model = world.find("./world/model[@name='orange_part']")
    if model is None:
        raise ObservationError("기준 부품 형상 누락")
    model.set("name", name)
    # 교체 전의 부품과 겹치지 않도록 준비 위치에 생성한 뒤 시험 출발점에 놓는다.
    model.find("pose").text = "0.15 -0.32 0.7801 0 0 0"
    inertial = model.find("./link/inertial")
    # 형상이 같으면 각 축의 관성 모멘트는 질량에 비례한다. g을 kg으로 변환한다.
    mass = settings.mass_grams / 1000
    ratio = mass / float(inertial.findtext("mass"))
    inertial.find("mass").text = str(mass)
    for axis in ("ixx", "iyy", "izz"):
        moment = inertial.find("inertia/" + axis)
        moment.text = str(float(moment.text) * ratio)
    # 부품의 두 접선 방향에 동일한 마찰계수를 지정한다.
    collision = model.find("./link/collision")
    surface = ElementTree.SubElement(collision, "surface")
    friction = ElementTree.SubElement(surface, "friction")
    parameters = ElementTree.SubElement(friction, "ode")
    for key in ("mu", "mu2"):
        ElementTree.SubElement(parameters, key).text = str(settings.friction_coefficient)
    root = ElementTree.Element("sdf", version="1.9")
    root.append(model)
    return ElementTree.tostring(root, encoding="unicode")
