.venv/Scripts/Activate.ps1
pip install -r requirements.txt
python generate_clouds.py
python filter_clouds.py
python lane_center.py