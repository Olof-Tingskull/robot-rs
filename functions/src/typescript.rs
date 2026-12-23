//! TypeScript as QuickJS can run it: everything that is only types is blanked out, so that every line stays where it was.
//! That the types are right is checked by `deno check`, before.

use oxc_allocator::Allocator;
use oxc_ast::ast::*;
use oxc_ast_visit::{Visit, walk};
use oxc_parser::Parser;
use oxc_span::{GetSpan, SourceType, Span};

pub struct Script {
    pub code: String,
    pub functions: Vec<Function_>,
}

/// An exported function, as it is written: its name, what it takes, and the words above it.
pub struct Function_ {
    pub name: String,
    /// Each thing it takes: its name, or the names of the numbers it is given by name.
    pub takes: Vec<Takes>,
    pub head: String,
    pub words: String,
}

pub enum Takes {
    One(String),
    Named(Vec<String>),
}

pub fn read(name: &str, source: &str) -> Result<Script, String> {
    let memory = Allocator::default();
    let parsed = Parser::new(&memory, source, SourceType::ts()).parse();
    if let Some(wrong) = parsed.diagnostics.first() {
        return Err(format!("{name}: {:?}", wrong.clone().with_source_code(source.to_string())));
    }
    let mut types = Types { source, spans: Vec::new(), wrong: None };
    types.visit_program(&parsed.program);
    if let Some(wrong) = types.wrong {
        return Err(format!("{name}: {wrong}"));
    }

    let mut code = source.as_bytes().to_vec();
    for span in types.spans {
        for byte in &mut code[span.start as usize..span.end as usize] {
            if *byte != b'\n' {
                *byte = b' ';
            }
        }
    }
    let functions = parsed.program.body.iter().filter_map(|statement| exported(statement, &parsed.program, source)).collect();
    Ok(Script { code: String::from_utf8(code).map_err(|e| e.to_string())?, functions })
}

fn exported(statement: &Statement, program: &Program, source: &str) -> Option<Function_> {
    let Statement::ExportDeclaration(export) = statement else { return None };
    let Declaration::FunctionDeclaration(function) = &export.declaration else { return None };
    let takes = function.params.items.iter().map(|item| match &item.pattern {
        BindingPattern::ObjectPattern(object) => {
            Takes::Named(object.properties.iter().filter_map(|p| p.key.static_name()).map(|n| n.to_string()).collect())
        }
        other => Takes::One(other.get_identifier_name().map(|n| n.to_string()).unwrap_or_default()),
    });
    let body = function.body.as_ref()?.span.start as usize;
    let above = program.comments.iter().rfind(|c| {
        c.is_block() && c.span.end <= statement.span().start && source[c.span.end as usize..statement.span().start as usize].trim().is_empty()
    });
    Some(Function_ {
        name: function.id.as_ref()?.name.to_string(),
        takes: takes.collect(),
        head: source[function.span.start as usize..body].trim().to_string(),
        words: above.map(|c| c.span.source_text(source).to_string()).unwrap_or_default(),
    })
}

struct Types<'s> {
    source: &'s str,
    spans: Vec<Span>,
    wrong: Option<String>,
}

impl Types<'_> {
    fn blank(&mut self, from: u32, to: u32) {
        self.spans.push(Span::new(from, to));
    }
}

impl<'a> Visit<'a> for Types<'_> {
    fn visit_statement(&mut self, it: &Statement<'a>) {
        match it {
            Statement::TSTypeAliasDeclaration(_) | Statement::TSInterfaceDeclaration(_) => self.spans.push(it.span()),
            Statement::ExportDeclaration(export) if export.declaration.is_type() => self.spans.push(it.span()),
            Statement::ImportDeclaration(import) if import.import_kind.is_type() => self.spans.push(it.span()),
            Statement::TSEnumDeclaration(_) => {
                self.wrong = Some("an enum is more than a type: use plain values".into());
            }
            _ => walk::walk_statement(self, it),
        }
    }

    fn visit_import_specifier(&mut self, it: &ImportSpecifier<'a>) {
        if it.import_kind.is_type() {
            // With the comma after it, if there is one.
            let rest = &self.source[it.span.end as usize..];
            let comma = rest.find(|c: char| !c.is_whitespace()).filter(|at| rest[*at..].starts_with(','));
            self.blank(it.span.start, it.span.end + comma.map_or(0, |at| at as u32 + 1));
        }
    }

    fn visit_ts_type_annotation(&mut self, it: &TSTypeAnnotation<'a>) {
        // With the question mark before it, as in `t?: number`.
        let before = self.source[..it.span.start as usize].trim_end();
        let from = if before.ends_with('?') { before.len() as u32 - 1 } else { it.span.start };
        self.blank(from, it.span.end);
    }

    fn visit_ts_type_parameter_declaration(&mut self, it: &TSTypeParameterDeclaration<'a>) {
        self.spans.push(it.span);
    }

    fn visit_ts_type_parameter_instantiation(&mut self, it: &TSTypeParameterInstantiation<'a>) {
        self.spans.push(it.span);
    }

    fn visit_ts_as_expression(&mut self, it: &TSAsExpression<'a>) {
        self.blank(it.expression.span().end, it.span.end);
        self.visit_expression(&it.expression);
    }

    fn visit_ts_satisfies_expression(&mut self, it: &TSSatisfiesExpression<'a>) {
        self.blank(it.expression.span().end, it.span.end);
        self.visit_expression(&it.expression);
    }

    fn visit_ts_non_null_expression(&mut self, it: &TSNonNullExpression<'a>) {
        self.blank(it.expression.span().end, it.span.end);
        self.visit_expression(&it.expression);
    }
}

#[test]
fn only_the_types_go() {
    let source = "import { type A, b } from './x.ts';\ninterface I { a: number }\n/** Adds. */\nexport function add(g: I, { a = 1, c }: { a?: number; c?: string } = {}, t?: number): number {\n  return (g.a as number) + a + b!;\n}\n";
    let script = read("add.ts", source).unwrap();
    assert_eq!(script.code.split_whitespace().collect::<Vec<_>>().join(" "), "import { b } from './x.ts'; /** Adds. */ export function add(g , { a = 1, c } = {}, t ) { return (g.a ) + a + b ; }");
    assert_eq!(script.code.lines().count(), source.lines().count());
    let add = &script.functions[0];
    assert_eq!((add.name.as_str(), add.words.as_str(), add.takes.len()), ("add", "/** Adds. */", 3));
    assert!(matches!(&add.takes[1], Takes::Named(names) if *names == ["a", "c"]));
}
