//! 화면 글(rviz_2d_overlay_msgs/OverlayText)의 글을 egui 글 배치로.
//! RViz 플러그인은 Qt 서식 글(HTML 일부)을 그린다 — 우리 노드가 쓰는 만큼만 따른다:
//! <b> <strong> <span style='color'> <div style='color;font-size:large|small'> <br> <table>/<tr>/<td align='right'> 와 &amp; 같은 이름 글자.
//! 태그가 없으면 줄바꿈을 그대로 둔 평글.
use eframe::egui::{text::LayoutJob, Color32, FontFamily, FontId, TextFormat};

#[derive(Clone)]
struct Style {
    color: Color32,
    bold: bool,
    size: f32,
}

pub fn looks_html(s: &str) -> bool {
    let l = s.to_ascii_lowercase();
    ["<b>", "<div", "<span", "<table", "<br", "<tr", "<td", "<i>", "<p"].iter().any(|t| l.contains(t))
}

fn parse_color(v: &str) -> Option<Color32> {
    let v = v.trim();
    if let Some(h) = v.strip_prefix('#') {
        let n = u32::from_str_radix(h, 16).ok()?;
        return match h.len() {
            6 => Some(Color32::from_rgb((n >> 16) as u8, (n >> 8) as u8, n as u8)),
            3 => Some(Color32::from_rgb(((n >> 8) & 0xf) as u8 * 17, ((n >> 4) & 0xf) as u8 * 17, (n & 0xf) as u8 * 17)),
            _ => None,
        };
    }
    match v {
        "red" => Some(Color32::RED),
        "white" => Some(Color32::WHITE),
        "yellow" => Some(Color32::YELLOW),
        "green" => Some(Color32::GREEN),
        "gray" | "grey" => Some(Color32::GRAY),
        _ => None,
    }
}

fn attr<'a>(tag: &'a str, name: &str) -> Option<&'a str> {
    let l = tag.to_ascii_lowercase();
    let i = l.find(&format!("{name}="))?;
    let rest = &tag[i + name.len() + 1..];
    let q = rest.chars().next()?;
    if q == '\'' || q == '"' {
        let end = rest[1..].find(q)?;
        Some(&rest[1..1 + end])
    } else {
        Some(rest.split(|c: char| c.is_whitespace() || c == '>').next().unwrap_or(""))
    }
}

fn apply_style(st: &mut Style, css: &str, base: f32) {
    for decl in css.split(';') {
        if let Some((k, v)) = decl.split_once(':') {
            match k.trim() {
                "color" => {
                    if let Some(c) = parse_color(v) {
                        st.color = c;
                    }
                }
                "font-size" => {
                    st.size = match v.trim() {
                        "large" => base * 1.2,
                        "x-large" => base * 1.44,
                        "small" => base * 0.83,
                        "x-small" => base * 0.69,
                        _ => st.size,
                    }
                }
                "font-weight" => st.bold = v.trim() == "bold",
                _ => {}
            }
        }
    }
}

fn unescape(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    let mut rest = s;
    while let Some(i) = rest.find('&') {
        out.push_str(&rest[..i]);
        let tail = &rest[i..];
        if let Some(j) = tail.find(';').filter(|j| *j <= 10) {
            let ent = &tail[1..j];
            let ch = match ent {
                "amp" => Some('&'),
                "lt" => Some('<'),
                "gt" => Some('>'),
                "quot" => Some('"'),
                "apos" | "#39" => Some('\''),
                "nbsp" => Some(' '),
                _ => ent
                    .strip_prefix("#x")
                    .and_then(|h| u32::from_str_radix(h, 16).ok())
                    .or_else(|| ent.strip_prefix('#').and_then(|d| d.parse().ok()))
                    .and_then(char::from_u32),
            };
            if let Some(c) = ch {
                out.push(c);
                rest = &tail[j + 1..];
                continue;
            }
        }
        out.push('&');
        rest = &tail[1..];
    }
    out.push_str(rest);
    out
}

fn push(job: &mut LayoutJob, text: &str, st: &Style) {
    if text.is_empty() {
        return;
    }
    // egui 기본 글꼴에는 굵은 판이 없어 굵게는 조금 밝게 + 크게 하지 않고 그대로 둔다(Qt 와 차이: 굵기)
    let color = if st.bold { st.color.gamma_multiply(1.0) } else { st.color };
    job.append(text, 0.0, TextFormat { font_id: FontId::new(st.size, FontFamily::Proportional), color, ..Default::default() });
}

fn ends_newline(job: &LayoutJob) -> bool {
    job.text.is_empty() || job.text.ends_with('\n')
}

/// 글 → 배치. base_size 는 글 크기(px), fg 는 기본 글 색
pub fn layout(text: &str, base_size: f32, fg: Color32, wrap_width: f32) -> LayoutJob {
    let mut job = LayoutJob::default();
    job.wrap.max_width = wrap_width;
    let base = Style { color: fg, bold: false, size: base_size };
    if !looks_html(text) {
        push(&mut job, text, &base);
        return job;
    }
    let mut stack: Vec<(String, Style)> = vec![("root".into(), base.clone())];
    let mut cell_in_row = 0usize;
    let mut rest = text;
    while !rest.is_empty() {
        if let Some(i) = rest.find('<') {
            // 글 부분: HTML 에서는 줄바꿈·여러 칸이 한 칸
            let raw = &rest[..i];
            if !raw.is_empty() {
                let collapsed: String = raw.split_whitespace().collect::<Vec<_>>().join(" ");
                let lead = raw.starts_with(char::is_whitespace) && !ends_newline(&job);
                let trail = raw.ends_with(char::is_whitespace) && !collapsed.is_empty();
                let mut t = String::new();
                if lead {
                    t.push(' ');
                }
                t.push_str(&collapsed);
                if trail {
                    t.push(' ');
                }
                let st = stack.last().unwrap().1.clone();
                push(&mut job, &unescape(&t), &st);
            }
            let Some(j) = rest[i..].find('>') else { break };
            let tag = &rest[i + 1..i + j];
            rest = &rest[i + j + 1..];
            let closing = tag.starts_with('/');
            let name: String = tag
                .trim_start_matches('/')
                .split(|c: char| c.is_whitespace() || c == '/')
                .next()
                .unwrap_or("")
                .to_ascii_lowercase();
            if closing {
                if let Some(pos) = stack.iter().rposition(|(n, _)| *n == name) {
                    if pos > 0 {
                        stack.truncate(pos);
                    }
                }
                match name.as_str() {
                    "div" | "p" | "tr" | "table" => {
                        if !ends_newline(&job) {
                            job.append("\n", 0.0, TextFormat::default());
                        }
                    }
                    _ => {}
                }
                continue;
            }
            let mut st = stack.last().unwrap().1.clone();
            if let Some(css) = attr(tag, "style") {
                apply_style(&mut st, css, base_size);
            }
            if let Some(c) = attr(tag, "color").and_then(parse_color) {
                st.color = c;
            }
            match name.as_str() {
                "br" => {
                    job.append("\n", 0.0, TextFormat::default());
                    continue;
                }
                "b" | "strong" | "th" => st.bold = true,
                "div" | "p" | "table" => {
                    if !ends_newline(&job) {
                        job.append("\n", 0.0, TextFormat::default());
                    }
                }
                "tr" => {
                    cell_in_row = 0;
                    if !ends_newline(&job) {
                        job.append("\n", 0.0, TextFormat::default());
                    }
                }
                "td" => {
                    if cell_in_row > 0 {
                        job.append("   ", 0.0, TextFormat { font_id: FontId::proportional(base_size), ..Default::default() });
                    }
                    cell_in_row += 1;
                }
                _ => {}
            }
            if !tag.ends_with('/') {
                stack.push((name, st));
            }
        } else {
            let collapsed: String = rest.split_whitespace().collect::<Vec<_>>().join(" ");
            let st = stack.last().unwrap().1.clone();
            push(&mut job, &unescape(&collapsed), &st);
            break;
        }
    }
    while job.text.ends_with('\n') {
        job.text.pop();
        if let Some(s) = job.sections.last_mut() {
            if s.byte_range.end > job.text.len() {
                s.byte_range.end = job.text.len();
            }
        }
        job.sections.retain(|s| s.byte_range.start < s.byte_range.end);
    }
    job
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn mission_overlay() {
        let h = "<div style='font-size:large;'><b>임무 · <span style='color:#4caf50;'>순찰 모드</span></b></div>\
                 <table cellspacing='0'><tr><td style='color:#9aa0a6;'>단계</td><td>-</td></tr></table>";
        let job = layout(h, 11.0, Color32::WHITE, 400.0);
        assert_eq!(job.text, "임무 · 순찰 모드\n단계   -");
        let green = job.sections.iter().find(|s| &job.text[s.byte_range.clone()] == "순찰 모드").unwrap();
        assert_eq!(green.format.color, Color32::from_rgb(0x4c, 0xaf, 0x50));
        assert!((green.format.font_id.size - 13.2).abs() < 1e-3);
    }
    #[test]
    fn plain_keeps_newlines() {
        let job = layout("candidates 3\ngoal: A #2", 13.0, Color32::WHITE, 400.0);
        assert_eq!(job.text, "candidates 3\ngoal: A #2");
    }
    #[test]
    fn entities() {
        assert_eq!(unescape("a &amp; b &lt;c&gt; &#9632;"), "a & b <c> ■");
    }
}
