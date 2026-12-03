"""SAM habla português do Brasil (2026-12-02: o professor da UNICAMP testa o SAM em português).

Os nós que o SAM reaproveita da fase Gazebo (pepper_cleaning: cleaner e autodock; pepper_visitors:
visitor_approach e place_navigator) vivem na branch `main` e falam espanhol. Eles não são alterados: os
wrappers do sam_coppelia (cleaner.py, autodock.py, visitor_approach.py) e o bridge da app (tools/sam_bridge.py)
passam o texto por `pt()` antes de falar ou de mostrar na app. Um texto que já está em português sai igual.

    pt("Llegué a a cozinha.")   -> "Cheguei à cozinha."
    pt("Me queda 18 % de batería. Voy a cargarme.") -> "Tenho 18 % de bateria. Vou me carregar."

Os nomes dos lugares e das zonas já vêm em português dos YAML do sam_coppelia (places.yaml, dirt.yaml); o
espanhol de place_navigator.to() põe "a"/"al" na frente, e `_to()` troca pela contração certa (ao, à).
"""
import re


def a(name):
    """«a» + nome com contração: o quarto -> ao quarto, a sala -> à sala."""
    for art, c in (("os ", "aos "), ("as ", "às "), ("o ", "ao "), ("a ", "à ")):
        if name.startswith(art):
            return c + name[len(art):]
    return "a " + name


def em(name):
    """«em» + nome: o quarto -> no quarto, a sala -> na sala."""
    for art, c in (("os ", "nos "), ("as ", "nas "), ("o ", "no "), ("a ", "na ")):
        if name.startswith(art):
            return c + name[len(art):]
    return "em " + name


def de(name):
    """«de» + nome: o sofá -> do sofá, a mesa -> da mesa."""
    for art, c in (("os ", "dos "), ("as ", "das "), ("o ", "do "), ("a ", "da ")):
        if name.startswith(art):
            return c + name[len(art):]
    return "de " + name


def _to(m, i=1):
    """nome depois do «a »/«al » do espanhol (place_navigator.to) → «ao»/«à» + nome"""
    return a(m.group(i))


# (regex, substituição); em ordem, cada uma sobre o texto inteiro
RULES = [
    # place_navigator
    (r"No conozco el lugar «(.*?)»\.", r"Não conheço o lugar «\1»."),
    (r"^Corro (?:al |a )(.+)\.$", lambda m: f"Vou correndo {_to(m)}."),
    (r"^Voy (?:al |a )(?=(?:o|a|os|as) )(.+)\.$", lambda m: f"Vou {_to(m)}."),
    (r"^Nav2 rechazó ir (?:al |a )(.+)\.$", lambda m: f"O Nav2 recusou ir {_to(m)}."),
    (r"^Llegué (?:al |a )(.+)\.$", lambda m: f"Cheguei {_to(m)}."),
    (r"^No pude llegar (?:al |a )(.+)\.$", lambda m: f"Não consegui chegar {_to(m)}."),
    (r"^Me detengo\.$", "Vou parar."),
    # autodock
    (r"Voy a la base de carga\.", "Vou para a base de carga."),
    (r"Un momento, salgo de la base de carga\.", "Um momento, vou sair da base de carga."),
    (r"Salgo de la base de carga para atenderte\.", "Saio da base de carga para te atender."),
    (r"Salgo de la base de carga\.", "Saio da base de carga."),
    (r"Cancelo el docking\.", "Cancelo o acoplamento."),
    (r"Ya estoy en la base de carga\.", "Já estou na base de carga."),
    (r"No pude acoplarme a la base de carga\.", "Não consegui me acoplar à base de carga."),
    (r"Me queda (\d+) % de batería\. Voy a cargarme\.", r"Tenho \1 % de bateria. Vou me carregar."),
    (r"Estoy en la base\. Cargando\.", "Estou na base. Carregando."),
    (r"Me separé de la base\.", "Saí da base."),
    (r"Batería al (\d+) %\. Salgo de la base\.", r"Bateria em \1 %. Saio da base."),
    # visitor_approach
    (r"Estoy atendiendo otra llamada\.", "Estou atendendo outra chamada."),
    (r"El visitante terminó la charla\.", "A pessoa encerrou a conversa."),
    (r"Nadie me habló en (\d+) s\.", r"Ninguém falou comigo em \1 s."),
    (r"^Error: ", "Erro: "),
    (r"Busco con la cámara a quien me habló\.", "Procuro com a câmera quem falou comigo."),
    (r"¿Sí\? Déjame ver quién me llama\.", "Sim? Deixa eu ver quem está me chamando."),
    (r"No sé dónde estoy \(sin localización\)\.", "Não sei onde estou (sem localização)."),
    (r"Sin localización \(AMCL\)\.", "Sem localização (AMCL)."),
    (r"No veo a nadie cerca\.", "Não vejo ninguém por perto."),
    (r"Sólo gente que pasa caminando\.", "Só gente passando."),
    (r"No encontré a nadie quieto cerca\.", "Não encontrei ninguém parado por perto."),
    (r"Sólo vi gente caminando\.", "Só vi gente andando."),
    (r"^Te veo, la persona de (.+)\. Voy hacia ti\.$", r"Estou te vendo, a pessoa de \1. Vou até você."),
    (r"^Te veo\. Voy hacia ti\.$", "Estou te vendo. Vou até você."),
    (r"^Persona a ([\d.]+) m", r"Pessoa a \1 m"),
    (r"Me pongo de frente\.", "Fico de frente."),
    (r"Hola, ¿en qué te puedo ayudar\?", "Olá, em que posso ajudar?"),
    (r"Lo siento, no consigo llegar hasta ti\.", "Desculpe, não consigo chegar até você."),
    (r"Nav2 no encontró cómo llegar\.", "O Nav2 não encontrou como chegar."),
    (r"Ahora necesito cargarme, me queda (\d+) % de batería\.",
     r"Agora preciso me carregar, tenho \1 % de bateria."),
    (r"Ahora necesito cargarme\.", "Agora preciso me carregar."),
    (r"Si quieres, ven a hablar conmigo a la base de carga\.", "Se quiser, venha falar comigo na base de carga."),
    (r"Terminó la charla\.", "A conversa terminou."),
    # cleaner
    (r"No conozco la zona (.+)\.", r"Não conheço a zona \1."),
    (r"Dejo de limpiar\.", "Paro de limpar."),
    (r"No pude cargarme; dejo la limpieza\.", "Não consegui me carregar; deixo a limpeza."),
    (r"Atiendo a un visitante\.", "Estou atendendo uma pessoa."),
    (r"Salgo de la base y empiezo a limpiar\.", "Saio da base e começo a limpar."),
    (r"Ahora voy a la base de carga; después me lo vuelves a pedir\.",
     "Agora vou para a base de carga; depois você me pede de novo."),
    (r"Empiezo a limpiar (?:el museo|la casa)\.", "Começo a limpar a casa toda."),
    (r"Empiezo a limpiar (.+)\.", r"Começo a limpar \1."),
    (r"Terminé de limpiar en (\d+) minutos", r"Terminei de limpar em \1 minutos"),
    (r": quedó (\d+) % limpio\.", r": ficou \1 % limpo."),
    (r"^Terminé (.+)\.$", r"Terminei \1."),
    (r"Sigo limpiando (.+)\.", r"Continuo limpando \1."),
]
RULES = [(re.compile(p), r) for p, r in RULES]


def pt(text):
    """Frase em espanhol dos nós da main → português. Sem regra que case, sai igual."""
    if not isinstance(text, str) or not text:
        return text
    for p, r in RULES:
        text = p.sub(r, text)
    return text
