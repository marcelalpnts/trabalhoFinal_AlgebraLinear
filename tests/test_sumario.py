from html.parser import HTMLParser
from pathlib import Path
import unittest

HTML = Path(__file__).resolve().parents[1] / "apresentacao_web" / "index.html"

class SumarioParser(HTMLParser):
    def __init__(self):
        super().__init__()
        self.sections = []
        self.current_section = None
        self.links = []
        self.current_link = None

    def handle_starttag(self, tag, attrs):
        attrs = dict(attrs)
        if tag == "section":
            self.current_section = attrs.get("id")
            self.sections.append(self.current_section)
        elif tag == "a" and self.current_section == "slide-sumario":
            self.links.append(attrs.get("href"))
        elif tag == "aside" and self.current_section == "slide-sumario":
            self.current_link = "notes"

class TesteSumario(unittest.TestCase):
    def test_sumario_esta_apos_capa_e_antes_do_conteudo(self):
        parser = SumarioParser()
        parser.feed(HTML.read_text(encoding="utf-8"))
        self.assertLess(parser.sections.index("slide-1"), parser.sections.index("slide-sumario"))
        self.assertLess(parser.sections.index("slide-sumario"), parser.sections.index("slide-2"))

    def test_seis_destinos_sao_ids_semanticos_existentes(self):
        parser = SumarioParser()
        parser.feed(HTML.read_text(encoding="utf-8"))
        destinations = [href.removeprefix("#/") for href in parser.links]
        self.assertEqual(len(destinations), 6)
        self.assertEqual(len(set(destinations)), 6)
        self.assertTrue(set(destinations).issubset(set(parser.sections)))
        self.assertTrue(all(not destination.isdecimal() for destination in destinations))

    def test_notas_orientam_abertura_de_vinte_segundos(self):
        source = HTML.read_text(encoding="utf-8")
        start = source.index('<section id="slide-sumario"')
        end = source.index("</section>", start)
        self.assertIn("20 segundos", source[start:end])

if __name__ == "__main__":
    unittest.main()
