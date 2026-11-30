//! Turnkey SoftAP + Captive Portal + `picoserve` Wi-Fi provisioning portal.

use alloc::{format, string::String, vec::Vec};
use core::{
    fmt::Write as _,
    net::Ipv4Addr,
    sync::atomic::{AtomicBool, Ordering},
};

use embassy_futures::select::{Either, select};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, signal::Signal};
use embassy_time::{Duration, Timer};
use picoserve::{
    extract::State,
    request::Request,
    response::{IntoResponse, Response, ResponseWriter, StatusCode},
    routing::{PathRouterService, RequestHandlerService, get, post_service},
};

use crate::{
    Error, Result,
    http_server::{HttpServer, HttpServerConfig},
    system::Radio,
    wifi::{ApConfig, CaptiveDnsConfig, WifiConfig},
};

#[cfg(feature = "storage")]
use crate::storage::CredentialStore;
#[cfg(feature = "storage")]
pub use crate::storage::WifiCredentials;

#[cfg(not(feature = "storage"))]
/// Validated Wi-Fi station credentials submitted via [`ProvisioningPortal`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct WifiCredentials {
    /// Network SSID (`1..=32` bytes).
    pub ssid: heapless::String<32>,
    /// Network passphrase (`0..=64` bytes).
    pub password: heapless::String<64>,
}

#[cfg(not(feature = "storage"))]
impl WifiCredentials {
    /// Construct validated [`WifiCredentials`].
    pub fn new(ssid: &str, password: &str) -> Result<Self> {
        if ssid.is_empty() || ssid.len() > 32 || password.len() > 64 {
            return Err(Error::InvalidCredentials);
        }
        let mut s = heapless::String::new();
        s.push_str(ssid).map_err(|_| Error::InvalidCredentials)?;
        let mut p = heapless::String::new();
        p.push_str(password)
            .map_err(|_| Error::InvalidCredentials)?;
        Ok(Self {
            ssid: s,
            password: p,
        })
    }
}

/// Configuration for [`ProvisioningPortal`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ProvisioningConfig {
    /// SoftAP configuration (`"esp-hal-air-setup"`, open, DHCP + captive DNS enabled by default).
    pub ap: ApConfig,
    /// HTTP server configuration (`port = 80`, `max_connections = 2` by default).
    pub http: HttpServerConfig,
    /// Page heading displayed in the provisioning web UI.
    pub title: heapless::String<48>,
    /// Grace delay after returning HTTP 200 on `/provision` before tearing down SoftAP (`250ms`).
    pub post_submit_delay: Duration,
    /// Optional overall timeout waiting for credentials (`None` waits indefinitely).
    pub timeout: Option<Duration>,
    /// Whether [`ProvisioningPortal::run`] should scan nearby Wi-Fi networks first (`false` by default).
    pub scan_before_ap: bool,
    /// Maximum nearby networks to list when scanning (`10` by default).
    pub max_scan_aps: usize,
}

impl Default for ProvisioningConfig {
    fn default() -> Self {
        #[cfg_attr(not(feature = "dhcp-server"), allow(unused_mut))]
        let mut ap = ApConfig::new("esp-hal-air-setup")
            .expect("static default provisioning SSID is valid")
            .with_captive_dns(Some(CaptiveDnsConfig::default()));

        #[cfg(feature = "dhcp-server")]
        if let Some(ref mut dhcp) = ap.dhcp_server {
            let mut url = heapless::String::new();
            let _ = url.push_str("http://192.168.4.1/");
            dhcp.captive_url = Some(url);
        }

        let mut title = heapless::String::new();
        let _ = title.push_str("ESP32 Wi-Fi Setup");

        Self {
            ap,
            http: HttpServerConfig::default(),
            title,
            post_submit_delay: Duration::from_millis(250),
            timeout: None,
            scan_before_ap: false,
            max_scan_aps: 10,
        }
    }
}

impl ProvisioningConfig {
    /// Create a [`ProvisioningConfig`] with the given SoftAP SSID.
    pub fn new(ap_ssid: &str) -> Result<Self> {
        let mut cfg = Self::default();
        cfg.ap = cfg.ap.with_ssid(ap_ssid)?;
        Ok(cfg)
    }

    /// Override the SoftAP configuration.
    pub fn with_ap(mut self, ap: ApConfig) -> Self {
        self.ap = ap;
        self
    }

    /// Override the HTTP server configuration.
    pub const fn with_http(mut self, http: HttpServerConfig) -> Self {
        self.http = http;
        self
    }

    /// Set the HTML portal title (truncated/rejected if `> 48` bytes).
    pub fn with_title(mut self, title: &str) -> Result<Self> {
        if title.is_empty() || title.len() > 48 {
            return Err(Error::HttpError);
        }
        let mut t = heapless::String::new();
        t.push_str(title).map_err(|_| Error::HttpError)?;
        self.title = t;
        Ok(self)
    }

    /// Set the delay after HTTP 200 on `/provision` before tearing down SoftAP.
    pub const fn with_post_submit_delay(mut self, delay: Duration) -> Self {
        self.post_submit_delay = delay;
        self
    }

    /// Set an optional overall provisioning timeout.
    pub const fn with_timeout(mut self, timeout: Option<Duration>) -> Self {
        self.timeout = timeout;
        self
    }

    /// Enable or disable scanning nearby Wi-Fi APs before starting the SoftAP.
    pub const fn with_scan_before_ap(mut self, scan: bool) -> Self {
        self.scan_before_ap = scan;
        self
    }

    pub(crate) fn validate(&self) -> Result<()> {
        self.ap.validate()?;
        self.http.validate()?;
        let total_sockets = 1 + self.ap.extra_reserved_sockets() + self.http.max_connections;
        if total_sockets > crate::overlay::WIFI_SOCKETS {
            return Err(Error::HttpError);
        }
        Ok(())
    }
}

struct PortalState {
    ap_ssid: String,
    ap_ip: Ipv4Addr,
    portal_url: String,
    title: String,
    networks: Vec<String>,
    provisioned: AtomicBool,
    submitted: Signal<CriticalSectionRawMutex, WifiCredentials>,
}

impl PortalState {
    fn new(config: &ProvisioningConfig, networks: Vec<String>) -> Self {
        let ap_ip = config.ap.ip_config.address.address();
        let portal_url = if config.http.port == 80 {
            format!("http://{ap_ip}/")
        } else {
            format!("http://{ap_ip}:{}/", config.http.port)
        };
        Self {
            ap_ssid: String::from(config.ap.ssid.as_str()),
            ap_ip,
            portal_url,
            title: String::from(config.title.as_str()),
            networks,
            provisioned: AtomicBool::new(false),
            submitted: Signal::new(),
        }
    }
}

fn html_escape(input: &str, out: &mut String) {
    for ch in input.chars() {
        match ch {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&#39;"),
            _ => out.push(ch),
        }
    }
}

fn render_portal_html(state: &PortalState) -> String {
    let mut html = String::with_capacity(1400);
    html.push_str(
        "<!DOCTYPE html><html><head><meta charset=\"utf-8\">\
         <meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">\
         <title>",
    );
    html_escape(&state.title, &mut html);
    html.push_str(
        "</title><style>\
         body{font-family:system-ui,-apple-system,sans-serif;max-width:420px;margin:2rem auto;padding:0 1rem;background:#0f172a;color:#e2e8f0}\
         .card{background:#1e293b;padding:1.5rem;border-radius:12px;box-shadow:0 4px 24px rgba(0,0,0,.35)}\
         h1{font-size:1.25rem;margin:0 0 .5rem}p{color:#94a3b8;font-size:.9rem;margin:0 0 1rem}\
         label{display:block;font-size:.85rem;margin:.75rem 0 .25rem;color:#cbd5e1}\
         input,select,button{width:100%;box-sizing:border-box;padding:.65rem .75rem;border-radius:8px;border:1px solid #334155;background:#0f172a;color:#f8fafc;font-size:.95rem}\
         button{margin-top:1rem;background:#38bdf8;color:#0f172a;font-weight:600;border:none;cursor:pointer}\
         .nets{display:flex;flex-wrap:wrap;gap:.4rem;margin-bottom:.75rem}\
         .chip{width:auto;margin:0;padding:.35rem .65rem;font-size:.8rem;background:#334155;color:#e2e8f0}\
         </style></head><body><div class=\"card\"><h1>",
    );
    html_escape(&state.title, &mut html);
    html.push_str("</h1><p>SoftAP: <b>");
    html_escape(&state.ap_ssid, &mut html);
    let _ = write!(html, "</b> ({})</p>", state.ap_ip);

    if !state.networks.is_empty() {
        html.push_str("<div class=\"nets\">");
        for ssid in &state.networks {
            html.push_str("<button type=\"button\" class=\"chip\" onclick=\"document.getElementById('ssid').value=this.textContent\">");
            html_escape(ssid, &mut html);
            html.push_str("</button>");
        }
        html.push_str("</div>");
    }

    html.push_str(
        "<form method=\"POST\" action=\"/provision\">\
         <label for=\"ssid\">Wi-Fi SSID</label>\
         <input id=\"ssid\" name=\"ssid\" required maxlength=\"32\" autocomplete=\"off\">\
         <label for=\"password\">Password (leave blank for open network)</label>\
         <input id=\"password\" name=\"password\" type=\"password\" maxlength=\"64\" autocomplete=\"off\">\
         <button type=\"submit\">Save &amp; Connect</button>\
         </form></div></body></html>",
    );
    html
}

async fn index_handler(State(state): State<&PortalState>) -> impl IntoResponse {
    Response::ok(render_portal_html(state)).with_content_type("text/html; charset=utf-8")
}

async fn status_handler(State(state): State<&PortalState>) -> impl IntoResponse {
    let provisioned = state.provisioned.load(Ordering::Acquire);
    let mut json = String::with_capacity(128);
    let _ = write!(
        json,
        "{{\"mode\":\"provisioning\",\"ap_ssid\":\"{}\",\"ip\":\"{}\",\"provisioned\":{}}}",
        state.ap_ssid.replace('\\', "\\\\").replace('"', "\\\""),
        state.ap_ip,
        provisioned
    );
    Response::ok(json).with_content_type("application/json")
}

async fn favicon_handler() -> impl IntoResponse {
    (StatusCode::NO_CONTENT, "")
}

async fn captive_redirect_handler(State(state): State<&PortalState>) -> impl IntoResponse {
    (
        StatusCode::FOUND,
        ("Location", state.portal_url.as_str()),
        ("Cache-Control", "no-store"),
        "Redirecting to Wi-Fi setup portal\r\n",
    )
}

struct CaptiveFallbackService;

impl PathRouterService<&PortalState, ()> for CaptiveFallbackService {
    async fn call_path_router_service<R: picoserve::io::Read, W: ResponseWriter<Error = R::Error>>(
        &self,
        state: &&PortalState,
        (): (),
        _path: picoserve::request::Path<'_>,
        request: Request<'_, R>,
        response_writer: W,
    ) -> core::result::Result<picoserve::ResponseSent, W::Error> {
        (
            StatusCode::FOUND,
            ("Location", state.portal_url.as_str()),
            ("Cache-Control", "no-store"),
            "Redirecting to Wi-Fi setup portal\r\n",
        )
            .write_to(request.body_connection.finalize().await?, response_writer)
            .await
    }
}

struct ProvisionSubmitService;

impl RequestHandlerService<&PortalState, ()> for ProvisionSubmitService {
    async fn call_request_handler_service<
        R: picoserve::io::Read,
        W: ResponseWriter<Error = R::Error>,
    >(
        &self,
        state: &&PortalState,
        (): (),
        mut request: Request<'_, R>,
        response_writer: W,
    ) -> core::result::Result<picoserve::ResponseSent, W::Error> {
        let is_json = request
            .parts
            .headers()
            .get("content-type")
            .and_then(|v| core::str::from_utf8(v.as_raw()).ok())
            .is_some_and(|ct| ct.to_ascii_lowercase().contains("application/json"));

        let parsed = match request.body_connection.body().read_all().await {
            Ok(body_bytes) => Ok(parse_provisioning_payload(is_json, body_bytes)),
            Err(_) => Err(()),
        };
        let conn = request.body_connection.finalize().await?;

        let Ok(parsed) = parsed else {
            return Response::new(StatusCode::BAD_REQUEST, "Failed to read request body\n")
                .write_to(conn, response_writer)
                .await;
        };
        match parsed {
            Ok(creds) => {
                let sent = if is_json {
                    Response::ok("{\"status\":\"saved\"}\n")
                        .with_content_type("application/json")
                        .write_to(conn, response_writer)
                        .await?
                } else {
                    Response::ok(
                        "<!DOCTYPE html><html><body style=\"font-family:sans-serif;padding:2rem\">\
                         <h2>Credentials saved!</h2>\
                         <p>ESP32 is switching to station mode and connecting to your Wi-Fi network.</p>\
                         </body></html>",
                    )
                    .with_content_type("text/html; charset=utf-8")
                    .write_to(conn, response_writer)
                    .await?
                };
                state.provisioned.store(true, Ordering::Release);
                state.submitted.signal(creds);
                Ok(sent)
            }
            Err(_) => {
                if is_json {
                    Response::new(
                        StatusCode::BAD_REQUEST,
                        "{\"error\":\"invalid ssid or password\"}\n",
                    )
                    .with_content_type("application/json")
                    .write_to(conn, response_writer)
                    .await
                } else {
                    Response::new(
                        StatusCode::BAD_REQUEST,
                        "<!DOCTYPE html><html><body style=\"font-family:sans-serif;padding:2rem\">\
                         <h2>Invalid Wi-Fi credentials</h2>\
                         <p>SSID must be 1..=32 bytes and password must be 0..=64 bytes.</p>\
                         <a href=\"/\">Back</a></body></html>",
                    )
                    .with_content_type("text/html; charset=utf-8")
                    .write_to(conn, response_writer)
                    .await
                }
            }
        }
    }
}

/// Parse either `application/x-www-form-urlencoded` or JSON (`{"ssid":...,"password":...}`)
/// into validated [`WifiCredentials`].
pub(crate) fn parse_provisioning_payload(
    hint_json: bool,
    body: &[u8],
) -> Result<WifiCredentials> {
    let text = core::str::from_utf8(body).map_err(|_| Error::InvalidCredentials)?;
    let trimmed = text.trim();
    if hint_json || trimmed.starts_with('{') {
        parse_json_credentials(trimmed)
    } else {
        parse_form_urlencoded(trimmed)
    }
}

fn decode_form_component(raw: &str) -> Result<String> {
    let bytes = raw.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0usize;
    while i < bytes.len() {
        match bytes[i] {
            b'+' => {
                out.push(b' ');
                i += 1;
            }
            b'%' => {
                let hi = *bytes.get(i + 1).ok_or(Error::InvalidCredentials)?;
                let lo = *bytes.get(i + 2).ok_or(Error::InvalidCredentials)?;
                let h = hex_val(hi).ok_or(Error::InvalidCredentials)?;
                let l = hex_val(lo).ok_or(Error::InvalidCredentials)?;
                out.push((h << 4) | l);
                i += 3;
            }
            b => {
                out.push(b);
                i += 1;
            }
        }
    }
    String::from_utf8(out).map_err(|_| Error::InvalidCredentials)
}

#[inline]
const fn hex_val(b: u8) -> Option<u8> {
    match b {
        b'0'..=b'9' => Some(b - b'0'),
        b'a'..=b'f' => Some(b - b'a' + 10),
        b'A'..=b'F' => Some(b - b'A' + 10),
        _ => None,
    }
}

fn parse_form_urlencoded(body: &str) -> Result<WifiCredentials> {
    let mut ssid: Option<String> = None;
    let mut password: Option<String> = None;

    for pair in body.split('&') {
        if pair.is_empty() {
            continue;
        }
        let (k_raw, v_raw) = pair.split_once('=').unwrap_or((pair, ""));
        let key = decode_form_component(k_raw)?;
        let val = decode_form_component(v_raw)?;
        if key == "ssid" {
            ssid = Some(val);
        } else if key == "password" {
            password = Some(val);
        }
    }

    let ssid = ssid.ok_or(Error::InvalidCredentials)?;
    let password = password.unwrap_or_default();
    WifiCredentials::new(&ssid, &password)
}

fn parse_json_string(bytes: &[u8], start_quote_idx: usize) -> Result<(String, usize)> {
    if bytes.get(start_quote_idx) != Some(&b'"') {
        return Err(Error::InvalidCredentials);
    }
    let mut out = String::new();
    let mut i = start_quote_idx + 1;
    while i < bytes.len() {
        let b = bytes[i];
        if b == b'"' {
            return Ok((out, i + 1));
        }
        if b == b'\\' {
            i += 1;
            let esc = *bytes.get(i).ok_or(Error::InvalidCredentials)?;
            match esc {
                b'"' => out.push('"'),
                b'\\' => out.push('\\'),
                b'/' => out.push('/'),
                b'b' => out.push('\x08'),
                b'f' => out.push('\x0C'),
                b'n' => out.push('\n'),
                b'r' => out.push('\r'),
                b't' => out.push('\t'),
                b'u' => {
                    let u_hex = bytes.get(i + 1..i + 5).ok_or(Error::InvalidCredentials)?;
                    let u_str =
                        core::str::from_utf8(u_hex).map_err(|_| Error::InvalidCredentials)?;
                    let code =
                        u16::from_str_radix(u_str, 16).map_err(|_| Error::InvalidCredentials)?;
                    i += 4;
                    if (0xD800..=0xDBFF).contains(&code) {
                        if bytes.get(i + 1..i + 3) != Some(b"\\u") {
                            return Err(Error::InvalidCredentials);
                        }
                        let lo_hex = bytes.get(i + 3..i + 7).ok_or(Error::InvalidCredentials)?;
                        let lo_str =
                            core::str::from_utf8(lo_hex).map_err(|_| Error::InvalidCredentials)?;
                        let lo = u16::from_str_radix(lo_str, 16)
                            .map_err(|_| Error::InvalidCredentials)?;
                        if !(0xDC00..=0xDFFF).contains(&lo) {
                            return Err(Error::InvalidCredentials);
                        }
                        let cp = 0x10000
                            + (((code as u32 - 0xD800) << 10) | (lo as u32 - 0xDC00));
                        let ch = char::from_u32(cp).ok_or(Error::InvalidCredentials)?;
                        out.push(ch);
                        i += 6;
                    } else {
                        let ch = char::from_u32(code as u32).ok_or(Error::InvalidCredentials)?;
                        out.push(ch);
                    }
                }
                _ => return Err(Error::InvalidCredentials),
            }
            i += 1;
        } else if b < 0x20 {
            return Err(Error::InvalidCredentials);
        } else {
            // Decode full UTF-8 character starting at `i`.
            let rest = core::str::from_utf8(&bytes[i..]).map_err(|_| Error::InvalidCredentials)?;
            let ch = rest.chars().next().ok_or(Error::InvalidCredentials)?;
            out.push(ch);
            i += ch.len_utf8();
        }
    }
    Err(Error::InvalidCredentials)
}

fn skip_json_ws(bytes: &[u8], mut i: usize) -> usize {
    while i < bytes.len() && matches!(bytes[i], b' ' | b'\t' | b'\r' | b'\n') {
        i += 1;
    }
    i
}

fn skip_json_value(bytes: &[u8], start: usize) -> Result<usize> {
    let i = skip_json_ws(bytes, start);
    let first = *bytes.get(i).ok_or(Error::InvalidCredentials)?;
    match first {
        b'"' => {
            let (_, next) = parse_json_string(bytes, i)?;
            Ok(next)
        }
        b'{' | b'[' => {
            let mut depth = 0usize;
            let mut idx = i;
            while idx < bytes.len() {
                match bytes[idx] {
                    b'"' => {
                        let (_, next) = parse_json_string(bytes, idx)?;
                        idx = next;
                        continue;
                    }
                    b'{' | b'[' => depth += 1,
                    b'}' | b']' => {
                        depth = depth.saturating_sub(1);
                        if depth == 0 {
                            return Ok(idx + 1);
                        }
                    }
                    _ => {}
                }
                idx += 1;
            }
            Err(Error::InvalidCredentials)
        }
        _ => {
            let mut idx = i;
            while idx < bytes.len() && !matches!(bytes[idx], b',' | b'}' | b' ' | b'\t' | b'\r' | b'\n')
            {
                idx += 1;
            }
            if idx == i {
                Err(Error::InvalidCredentials)
            } else {
                Ok(idx)
            }
        }
    }
}

fn parse_json_credentials(body: &str) -> Result<WifiCredentials> {
    let bytes = body.as_bytes();
    let mut i = skip_json_ws(bytes, 0);
    if bytes.get(i) != Some(&b'{') {
        return Err(Error::InvalidCredentials);
    }
    i = skip_json_ws(bytes, i + 1);

    let mut ssid: Option<String> = None;
    let mut password: Option<String> = None;

    if bytes.get(i) == Some(&b'}') {
        return Err(Error::InvalidCredentials);
    }

    loop {
        i = skip_json_ws(bytes, i);
        let (key, after_key) = parse_json_string(bytes, i)?;
        i = skip_json_ws(bytes, after_key);
        if bytes.get(i) != Some(&b':') {
            return Err(Error::InvalidCredentials);
        }
        i = skip_json_ws(bytes, i + 1);

        if key == "ssid" {
            let (val, next) = parse_json_string(bytes, i)?;
            ssid = Some(val);
            i = next;
        } else if key == "password" {
            if bytes.get(i..i + 4) == Some(b"null") {
                password = Some(String::new());
                i += 4;
            } else {
                let (val, next) = parse_json_string(bytes, i)?;
                password = Some(val);
                i = next;
            }
        } else {
            i = skip_json_value(bytes, i)?;
        }

        i = skip_json_ws(bytes, i);
        match bytes.get(i) {
            Some(b',') => i += 1,
            Some(b'}') => {
                if skip_json_ws(bytes, i + 1) != bytes.len() {
                    return Err(Error::InvalidCredentials);
                }
                break;
            }
            _ => return Err(Error::InvalidCredentials),
        }
    }

    let ssid = ssid.ok_or(Error::InvalidCredentials)?;
    let password = password.unwrap_or_default();
    WifiCredentials::new(&ssid, &password)
}

/// Turnkey SoftAP captive provisioning portal using `edge-dhcp`, captive DNS, `picoserve`,
/// and (when `storage` feature is enabled) [`CredentialStore`].
pub struct ProvisioningPortal {
    config: ProvisioningConfig,
}

impl ProvisioningPortal {
    /// Create a [`ProvisioningPortal`] with default settings and SoftAP SSID `ap_ssid`.
    pub fn new(ap_ssid: &str) -> Result<Self> {
        Self::with_config(ProvisioningConfig::new(ap_ssid)?)
    }

    /// Create a [`ProvisioningPortal`] with explicit [`ProvisioningConfig`].
    pub fn with_config(config: ProvisioningConfig) -> Result<Self> {
        config.validate()?;
        Ok(Self { config })
    }

    /// Returns the portal configuration.
    pub const fn config(&self) -> &ProvisioningConfig {
        &self.config
    }

    /// Run the SoftAP provisioning portal until valid credentials are submitted (or timeout).
    ///
    /// If `config.scan_before_ap` is `true`, performs a quick STA scan first so nearby SSIDs
    /// appear as clickable chips in the portal UI.
    pub async fn run(&self, radio: &mut Radio) -> Result<WifiCredentials> {
        if self.config.scan_before_ap {
            self.scan_and_run(radio, self.config.max_scan_aps).await
        } else {
            self.run_inner(radio, Vec::new()).await
        }
    }

    /// Scan up to `max_aps` nearby Wi-Fi networks in STA mode, reset Zone B, then run the
    /// SoftAP provisioning portal with those SSIDs displayed as quick-select buttons.
    pub async fn scan_and_run(
        &self,
        radio: &mut Radio,
        max_aps: usize,
    ) -> Result<WifiCredentials> {
        let mut networks = Vec::new();
        let scan_res = radio
            .with_wifi(WifiConfig::default(), async |wifi| wifi.scan(max_aps).await)
            .await;
        if let Ok(aps) = scan_res {
            for ap in aps {
                let s = ap.ssid.as_str();
                if !s.is_empty() && !networks.iter().any(|existing: &String| existing == s) {
                    networks.push(String::from(s));
                }
            }
        }
        self.run_inner(radio, networks).await
    }

    /// Run the SoftAP provisioning portal with caller-supplied candidate SSIDs.
    pub async fn run_with_networks(
        &self,
        radio: &mut Radio,
        networks: &[&str],
    ) -> Result<WifiCredentials> {
        let owned = networks
            .iter()
            .filter(|s| !s.is_empty())
            .map(|&s| String::from(s))
            .collect();
        self.run_inner(radio, owned).await
    }

    async fn run_inner(
        &self,
        radio: &mut Radio,
        networks: Vec<String>,
    ) -> Result<WifiCredentials> {
        let state = PortalState::new(&self.config, networks);
        let state_ref = &state;
        let post_delay = self.config.post_submit_delay;
        let timeout = self.config.timeout;
        let http_cfg = self.config.http;

        let router = picoserve::Router::from_service(CaptiveFallbackService)
            .route("/", get(index_handler))
            .route("/favicon.ico", get(favicon_handler))
            .route("/status", get(status_handler))
            .route("/provision", post_service(ProvisionSubmitService))
            .route("/generate_204", get(captive_redirect_handler))
            .route("/gen_204", get(captive_redirect_handler))
            .route("/hotspot-detect.html", get(captive_redirect_handler))
            .route("/library/test/success.html", get(captive_redirect_handler))
            .route("/connecttest.txt", get(captive_redirect_handler))
            .route("/ncsi.txt", get(captive_redirect_handler))
            .route("/redirect", get(captive_redirect_handler))
            .route("/canonical.html", get(captive_redirect_handler))
            .route("/success.txt", get(captive_redirect_handler));

        let creds: WifiCredentials = radio
            .with_ap(self.config.ap.clone(), async |ap| {
                let net = ap.net();
                let server = HttpServer::with_config(net, http_cfg)?;

                let wait_creds = async {
                    let creds = state_ref.submitted.wait().await;
                    if post_delay.as_ticks() > 0 {
                        Timer::after(post_delay).await;
                    }
                    Ok(creds)
                };

                let deadline_fut = async {
                    match timeout {
                        Some(limit) => {
                            Timer::after(limit).await;
                            Err::<WifiCredentials, Error>(Error::HttpError)
                        }
                        None => core::future::pending().await,
                    }
                };

                let http_fut = server.serve_with_state_until(
                    &router,
                    &state_ref,
                    core::future::pending(),
                );
                let portal_wait = async {
                    match select(wait_creds, deadline_fut).await {
                        Either::First(res) => res,
                        Either::Second(err) => err,
                    }
                };

                match select(portal_wait, http_fut).await {
                    Either::First(res) => res,
                    Either::Second(Err(err)) => Err(err),
                    Either::Second(Ok(())) => Err(Error::HttpError),
                }
            })
            .await?;

        Ok(creds)
    }

    /// Run the provisioning portal and persist submitted credentials into `store` (Core 1 safe).
    #[cfg(feature = "storage")]
    pub async fn run_and_save(
        &self,
        radio: &mut Radio,
        store: &mut CredentialStore<'_>,
    ) -> Result<WifiCredentials> {
        let creds = self.run(radio).await?;
        store.save_wifi_credentials(&creds).await?;
        Ok(creds)
    }

    /// Load stored credentials from `store`, connect in STA mode if valid, or fall back to the
    /// SoftAP provisioning portal, save new credentials, and return the connected [`WifiSession`](crate::wifi::WifiSession).
    #[cfg(feature = "storage")]
    pub async fn connect_or_provision(
        &self,
        mut radio: Radio,
        store: &mut CredentialStore<'_>,
        wifi_config: WifiConfig,
    ) -> Result<(crate::wifi::WifiSession, WifiCredentials)> {
        if let Some(creds) = store.load_wifi_credentials().await? {
            let mut wifi = radio.start_wifi(wifi_config).await?;
            if wifi.connect(&creds.ssid, &creds.password).await.is_ok() {
                return Ok((wifi, creds));
            }
            log::warn!(
                "Stored Wi-Fi credentials for '{}' failed; starting provisioning portal",
                creds.ssid
            );
            radio = wifi.stop().await?;
        }

        let creds = self.run_and_save(&mut radio, store).await?;
        let mut wifi = radio.start_wifi(wifi_config).await?;
        if let Err(err) = wifi.connect(&creds.ssid, &creds.password).await {
            let _ = wifi.stop().await;
            return Err(err);
        }
        Ok((wifi, creds))
    }
}
