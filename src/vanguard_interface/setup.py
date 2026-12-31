"""파이썬 패키지와 ROS 2 패키지 정보를 설치한다."""

from setuptools import setup


package_name = "vanguard_interface"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        # 패키지 검색용 표시 파일과 ROS 2 명세 파일을 설치 공간에 복사한다.
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", ["launch/docking_task.launch.py"]),
    ],
    # ROS 메시지와 구독에 필요한 의존성은 패키지 명세 파일에 선언한다.
    install_requires=["setuptools"],
    maintainer="Lee",
    maintainer_email="lee@todo.todo",
    description="터틀봇과 CCTV 데이터 구독 및 상황 종료 요청을 제공한다.",
    license="TODO: License declaration",
    entry_points={
        "console_scripts": [
            "task_manager = vanguard_interface.docking_task:task_main",
            "cctv_equipment_test = vanguard_interface.equipment_test:main",
            "cam_sub = vanguard_interface.cam_sub:main",
            "amr_sub = vanguard_interface.amr_sub:main",
            "events = vanguard_interface.events:main",
        ],
    },
)
