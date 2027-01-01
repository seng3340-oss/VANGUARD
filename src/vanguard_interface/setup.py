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
    ],
    # ROS 메시지와 통신에 필요한 의존성은 패키지 명세 파일에 선언한다.
    install_requires=["setuptools"],
    maintainer="Lee",
    maintainer_email="lee@todo.todo",
    description="터틀봇 데이터, CCTV 영상, AMR 상태 구독과 AMR 명령 발행을 제공한다.",
    license="TODO: License declaration",
    entry_points={
        "console_scripts": [
            "cam_sub = vanguard_interface.cam_sub:main",
            "amr_sub = vanguard_interface.amr_sub:main",
            "amr_pub = vanguard_interface.amr_pub:main",
        ],
    },
)
