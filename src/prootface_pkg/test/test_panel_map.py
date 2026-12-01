import unittest
from prootface_pkg.panel_map import convert


def layout():
    return dict(schema=1,visual_layout_only=True,positions=[[0,0],[1,0],[0,1],[1,1]],
        frame_size=[2,2],fit=dict(mm_per_pixel=1,offset_mm=[0,0]))


class PanelMapTests(unittest.TestCase):
    def test_explicit_driver_order_right_orientation_and_unused_slots(self):
        wiring=[['right',0,0],['left',1,1],None,['left',0,0]]
        result=convert(wiring,layout(),2,2,2,2,'canonical')
        self.assertEqual(result['pixels'],[['right',1,0],['left',1,1],None,['left',0,0]])
        self.assertEqual(convert([['right',1,0]],layout(),2,2,1,1,'mirrored')['pixels'],
                         [['right',1,0]])

    def test_rejects_guessed_side_orientation_wrong_driver_count_and_unpopulated_sites(self):
        for coordinates,leds,strips,right in [
            ([['right',0,0]],1,1,None),([['left',0,0]],2,1,None),
            ([['left',9,0]],1,1,None),([['left',True,0]],1,1,None)]:
            with self.assertRaises(ValueError):
                convert(coordinates,layout(),2,2,leds,strips,right)

    def test_checked_in_single_panel_id_requires_its_explicit_column_reflection(self):
        import json
        from pathlib import Path
        import prootface
        root=Path(__file__).resolve().parents[2]
        source=root/'proto_panel_display_pkg/proto_panel_display_pkg/id.txt'
        layout_path=Path(prootface.__file__).resolve().parent.parent/'assets/current/panel-layout.json'
        points=[['left',*map(int,line.split())] for line in source.read_text().splitlines() if line.strip()]
        data=json.loads(layout_path.read_text())
        with self.assertRaises(ValueError):
            convert(points,data,256,144,150,8)
        result=convert(points,data,256,144,150,8,left_grid='mirrored')
        self.assertEqual(len(result['pixels']),1200)
        self.assertGreater(sum(p is not None for p in result['pixels']),1000)

    def test_single_panel_preset_is_exactly_the_existing_ordered_map(self):
        import json
        from pathlib import Path
        import prootface
        root=Path(__file__).resolve().parents[2]
        source=root/'proto_panel_display_pkg/proto_panel_display_pkg/id.txt'
        layout=Path(prootface.__file__).resolve().parent.parent/'assets/current/panel-layout.json'
        points=[['left',*map(int,line.split())] for line in source.read_text().splitlines() if line.strip()]
        expected=convert(points,json.loads(layout.read_text()),256,144,150,8,left_grid='mirrored')
        shipped=Path(__file__).resolve().parents[1]/'config/single-panel-256x144.json'
        self.assertEqual(json.loads(shipped.read_text()),expected)
