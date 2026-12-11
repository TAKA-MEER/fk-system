from setuptools import setup

package_name = 'fk_auto'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    # 仮の画面の資源。witness_web.py はパッケージの中（__file__ の隣）から読むので、
    # インストール先のパッケージにも入れる（share だけだと colcon でビルドしたもので開かない）
    package_data={package_name: ['witness_web/*.html', 'witness_web/*.js']},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # 仮の画面の資源（WP-WIT-02。witness_web.py はパッケージ内から読む）
        ('share/' + package_name + '/witness_web',
         ['fk_auto/witness_web/index.html', 'fk_auto/witness_web/app.js',
          'fk_auto/witness_web/page.js']),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='FK Team',
    maintainer_email='dev@example.com',
    description='fk-system 自律測定の移動',
    license='MIT',
    entry_points={
        'console_scripts': [
            'auto_runner = fk_auto.auto_runner:main',
        ],
    },
)
